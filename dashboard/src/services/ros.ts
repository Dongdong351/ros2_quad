import { Ros, Service, Topic } from "roslib";

// ROS 2 제어기와의 모든 통신 (rosbridge v2). React, DOM 의존 없음 → Node에서도 그대로 돈다.
// 인터페이스 출처: ros2_quad docs/INTERFACES.md, quad_msgs/msg/QuadState.msg, quad_msgs/srv/SetLocomotionMode.srv

/** `/set_locomotion_mode` 요청 값 */
export const LocomotionMode = {
  PASSIVE: 0, // 착석
  STAND: 1,
  WALK: 2,
  DAMPING: 3, // 소프트 정지
  CLEAR: 4, // ERROR 해제
} as const;
export const MODE_NAMES = ["PASSIVE", "STAND", "WALK", "DAMPING", "CLEAR"];

/** `QuadState.state` 값 순서 그대로 */
export const STATE_NAMES = [
  "PASSIVE",
  "STAND_UP",
  "STAND",
  "ALIGN_JOIN",
  "WALK",
  "RETURN",
  "SIT_DOWN",
  "ERROR",
  "INIT",
];
export const STATE_STAND_UP = 1;
export const STATE_STAND = 2;
export const STATE_RETURN = 5;
export const STATE_ERROR = 7;

export interface QuadState {
  state: number;
  fault_code: number;
  last_stop_detail: string;
  velocity_command: number[];
}

export interface Battery {
  voltage: number | null; // V. rosbridge는 NaN을 null로 보낸다
  receivedAt: number; // Date.now(), 이 브라우저의 시각
}

export interface SetModeResponse {
  accepted: boolean;
  message: string;
}

/** x: 전진 m/s, y: 좌측 m/s, yaw: 반시계 rad/s (ROS 관례) */
export type MoveCommand = { x: number; y: number; yaw: number };

// 제어기 상한. 넘는 값은 여기서 잘라 보낸다.
// ros2_quad src/quad_bringup/config/quad_core.yaml의 제어기 상한과 같다
export const X_LIMIT = 0.6; // m/s
export const Y_LIMIT = 0.4; // m/s
export const YAW_LIMIT = 0.6981317008; // rad/s (40°/s)

const PUBLISH_PERIOD_MS = 50; // 20 Hz. 로봇은 0.5 s 지난 명령을 0으로 본다 → 링크가 끊기면 로봇이 선다
const ZERO_REPEAT = 3; // 명령이 0으로 돌아오면 0을 이만큼 보내고 송신을 멈춘다
const WALK_RETRY_MS = 3000; // WALK 요청 후 이만큼 지나도 STAND면 다시 요청
const CONNECT_TIMEOUT_MS = 5000;
const SERVICE_TIMEOUT_MS = 3000;
const STATE_THROTTLE_MS = 100; // 화면용 10 Hz (원본 50 Hz)
const STREAM_THROTTLE_MS = 100; // subscribe()로 받는 토픽(카메라 등)도 최대 10 Hz

const clamp = (value: number, limit: number) =>
  Math.min(Math.max(value, -limit), limit);

const isZero = (c: MoveCommand) => c.x === 0 && c.y === 0 && c.yaw === 0;

export const toTwist = (c: MoveCommand) => ({
  linear: { x: clamp(c.x, X_LIMIT), y: clamp(c.y, Y_LIMIT), z: 0 },
  angular: { x: 0, y: 0, z: clamp(c.yaw, YAW_LIMIT) },
});

export class QuadRos {
  onState?: (state: QuadState) => void;
  onBattery?: (battery: Battery) => void;
  onClose?: () => void;
  /** 모드 요청이 거부되거나 실패했을 때 (자동 WALK 요청 포함) */
  onModeRejected?: (mode: number, message: string) => void;

  private ros: Ros | null = null;
  // 페이지가 구독하는 토픽 (/quad_state 말고). 연결이 바뀌면 새 연결에 다시 단다
  private subscriptions = new Map<
    string,
    { messageType: string; callback: (message: any) => void; topic?: Topic }
  >();
  private cmdVel: Topic | null = null;
  private modeService: Service<{ mode: number }, SetModeResponse> | null =
    null;
  private cancelNavService: Service<object, unknown> | null = null;
  private state: QuadState | null = null;
  private command: MoveCommand = { x: 0, y: 0, yaw: 0 };
  private timer: ReturnType<typeof setInterval> | undefined;
  private zerosLeft = 0;
  private walkPending = false;
  private walkRequestedAt = -Infinity;

  get isConnected() {
    return this.ros?.isConnected ?? false;
  }

  /** WebSocket이 열리면 resolve. 실패하거나 5 s 안에 안 열리면 reject */
  connect = (url: string) => {
    this.close();
    // 재연결 때 roslib 내부 재구독 상태가 남지 않게 연결마다 새로 만든다
    const ros = new Ros();
    this.ros = ros;

    return new Promise<void>((resolve, reject) => {
      const timeoutId = setTimeout(() => {
        reject(new Error(`rosbridge 연결 시간 초과 (${url})`));
        ros.close();
      }, CONNECT_TIMEOUT_MS);

      ros.on("connection", () => {
        clearTimeout(timeoutId);
        this.cmdVel = new Topic({
          ros,
          name: "/cmd_vel_teleop",
          messageType: "geometry_msgs/msg/Twist",
        });
        this.modeService = new Service({
          ros,
          name: "/set_locomotion_mode",
          serviceType: "quad_msgs/srv/SetLocomotionMode",
        });
        this.cancelNavService = new Service({
          ros,
          name: "/navigate_to_pose/_action/cancel_goal",
          serviceType: "action_msgs/srv/CancelGoal",
        });
        new Topic<QuadState>({
          ros,
          name: "/quad_state",
          messageType: "quad_msgs/msg/QuadState",
          throttle_rate: STATE_THROTTLE_MS,
          queue_length: 1,
        }).subscribe((state) => {
          this.state = state;
          this.onState?.(state);
        });
        new Topic<{ voltage: number | null }>({
          ros,
          name: "/battery_state",
          messageType: "sensor_msgs/msg/BatteryState",
          queue_length: 1,
        }).subscribe(({ voltage }) =>
          this.onBattery?.({ voltage, receivedAt: Date.now() }),
        );
        for (const name of this.subscriptions.keys()) this.attach(name);
        resolve();
      });

      ros.on("close", () => {
        clearTimeout(timeoutId);
        reject(new Error(`rosbridge 연결 실패 (${url})`)); // 이미 열렸으면 무시됨
        if (this.ros !== ros) return; // 이전 연결의 늦은 close
        this.reset();
        this.onClose?.();
      });

      ros.connect(url).catch((error) => {
        clearTimeout(timeoutId);
        reject(error);
      });
    });
  };

  close = () => {
    const ros = this.ros;
    this.reset();
    ros?.close();
  };

  /** 토픽 구독. 연결 전이나 끊긴 동안 부르면 다음 연결 때 단다. 같은 이름은 하나만 */
  subscribe = <T>(
    name: string,
    messageType: string,
    callback: (message: T) => void,
  ) => {
    this.unsubscribe(name);
    this.subscriptions.set(name, { messageType, callback });
    if (this.isConnected) this.attach(name);
  };

  unsubscribe = (name: string) => {
    this.subscriptions.get(name)?.topic?.unsubscribe();
    this.subscriptions.delete(name);
  };

  private attach(name: string) {
    const sub = this.subscriptions.get(name);
    if (!sub || !this.ros) return;
    sub.topic = new Topic({
      ros: this.ros,
      name,
      messageType: sub.messageType,
      throttle_rate: STREAM_THROTTLE_MS,
      queue_length: 1,
    });
    sub.topic.subscribe(sub.callback);
  }

  private reset() {
    this.stopLoop();
    this.ros = null;
    this.cmdVel = null;
    this.modeService = null;
    this.cancelNavService = null;
    this.state = null;
    this.command = { x: 0, y: 0, yaw: 0 };
    this.walkPending = false;
    this.walkRequestedAt = -Infinity;
  }

  /** 응답이 와도 상태 도달이 아니라 요청 수락일 뿐이다. 실패해도 reject하지 않는다 */
  setMode = (mode: number) =>
    new Promise<SetModeResponse>((resolve) => {
      // roslib은 끊긴 동안의 요청을 쌓아뒀다가 재연결 때 보낸다 → 끊겼으면 보내지 않는다
      if (!this.modeService || !this.isConnected) {
        resolve({ accepted: false, message: "로봇에 연결되어 있지 않습니다." });
        return;
      }
      setTimeout(
        () => resolve({ accepted: false, message: "응답이 없습니다." }),
        SERVICE_TIMEOUT_MS,
      );
      this.modeService.callService({ mode }, resolve, (error) =>
        resolve({ accepted: false, message: error }),
      );
    }).then((response) => {
      if (!response.accepted) this.onModeRejected?.(mode, response.message);
      return response;
    });

  /** Nav2 목표를 모두 취소(빈 요청). 응답을 기다리지 않고, Nav2가 없어도(서비스 없음) 조용히 넘어간다 */
  cancelNavGoal = () => {
    if (!this.cancelNavService || !this.isConnected) return;
    try {
      this.cancelNavService.callService({}, undefined, (error) =>
        console.debug("Nav2 목표 취소 안 됨:", error),
      );
    } catch (error) {
      console.debug("Nav2 목표 취소 안 됨:", error);
    }
  };

  /**
   * STOP: 명령 0 + STAND 요청 + Nav2 목표 취소. 조이스틱이 이미 0이어도 Nav2 주행을 세운다.
   * STAND는 서 있거나 걷는 상태(STAND_UP~RETURN)에서만 요청한다. 앉아 있거나 앉는 중이면 로봇이 일어서기 때문.
   * Wi-Fi가 끊기면 로봇에 닿지 않는다 → 비상정지 담당자가 로봇 옆에 있어야 한다
   */
  stop = () => {
    this.setCommand({ x: 0, y: 0, yaw: 0 });
    const state = this.state?.state ?? -1; // 상태를 모르면 STAND를 요청하지 않는다
    if (state >= STATE_STAND_UP && state <= STATE_RETURN)
      void this.setMode(LocomotionMode.STAND);
    this.cancelNavGoal();
  };

  /**
   * 현재 속도 명령 갱신. 0이 아니면 20 Hz 송신을 시작하고, 0으로 돌아오면 0을 몇 번 보낸 뒤 멈춘다.
   * 움직이기 시작할 때마다 Nav2 목표를 취소한다 → 조이스틱을 놓아도 Nav2가 다시 움직이지 않는다
   */
  setCommand = (command: MoveCommand) => {
    if (isZero(this.command) && !isZero(command)) {
      this.walkPending = true;
      this.cancelNavGoal();
    }
    this.command = command;
    if (this.timer === undefined && this.cmdVel && !isZero(command)) {
      this.timer = setInterval(this.tick, PUBLISH_PERIOD_MS);
      this.tick();
    }
  };

  private tick = () => {
    const moving = !isZero(this.command);
    if (moving) this.zerosLeft = ZERO_REPEAT;
    else if (this.zerosLeft-- <= 0) return this.stopLoop();
    if (!this.cmdVel || !this.isConnected) return this.stopLoop();
    this.cmdVel.publish(toTwist(this.command));

    // 속도 명령은 WALK에서만 먹는다. STAND에서 움직이기 시작했을 때만 WALK를 요청한다.
    // 다른 상태(PASSIVE 등)에서 시작했거나 STAND를 벗어나면 자동 요청을 끝낸다
    if (!moving || !this.walkPending) return;
    if (this.state?.state !== STATE_STAND) {
      this.walkPending = false;
      return;
    }
    const now = Date.now();
    if (now - this.walkRequestedAt < WALK_RETRY_MS) return;
    this.walkRequestedAt = now;
    void this.setMode(LocomotionMode.WALK);
  };

  private stopLoop() {
    clearInterval(this.timer);
    this.timer = undefined;
    this.zerosLeft = 0;
  }
}
