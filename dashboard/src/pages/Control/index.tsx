import {
  alpha,
  Box,
  Stack,
  SvgIcon,
  Typography,
  useMediaQuery,
  useTheme,
} from "@mui/material";
import type { IJoystickChangeValue } from "rc-joystick";
import { enqueueSnackbar } from "notistack";
import {
  useCallback,
  useEffect,
  useRef,
  useState,
  type PointerEvent,
} from "react";
import { useOutletContext } from "react-router-dom";
import Header from "./Header";
import StyledJoystick from "./StyledJoystick";
import type { RootLayoutContext } from "../../router/RootLayout";
import MenuButtonGroup from "./MenuButtonGroup";
import MenuButton from "./MenuButton";
import DogStandingSvg from "../../assets/icons/dog_standing.svg?react";
import DogSittingSvg from "../../assets/icons/dog_sitting.svg?react";
import CameraViewer from "../../components/CameraViewer";

import { KeyboardDoubleArrowLeftRounded as KeyboardDoubleArrowLeftRoundedIcon } from "@mui/icons-material";
import MotionPlannerDrawer from "./MotionPlannerDrawer";
import {
  LocomotionMode,
  X_LIMIT,
  Y_LIMIT,
  YAW_LIMIT,
  type MoveCommand,
} from "../../services/ros";

const JOYSTICK_DEAD_ZONE = 0.01;
// 조이스틱 최대 기울기 = 제어기 상한 (0.6 m/s, 0.4 m/s, 40°/s). 모션 플래너는 따로 0.3 / 0.3 / 30°/s
const JOY_VX_MAX = X_LIMIT;
const JOY_VY_MAX = Y_LIMIT;
const JOY_WZ_MAX = YAW_LIMIT;
// 화면 표시 갱신 주기. 송신(20 Hz)은 services/ros.ts가 한다
const DISPLAY_INTERVAL_MS = 100;

const normalizeAxisValue = (value: number) => {
  if (Math.abs(value) < JOYSTICK_DEAD_ZONE) {
    return 0;
  }

  return Number(value.toFixed(3));
};

/**
 * 조이스틱 벡터를 로봇 몸체 좌표계 명령으로 옮긴다.
 *
 * 두 좌표계가 다르다.
 * - 조이스틱(`getJoystickVector`)은 화면 기준이다. x는 오른쪽, y는 위쪽이 양수다.
 * - 로봇은 ROS 관례를 따른다. x는 전진, y는 **좌측**, yaw는 반시계가 양수다.
 *   `config/robot.rs`의 `LEG_ORIGINS`에서 FL이 y=+0.18, FR이 y=-0.18인 것으로 확정된다.
 *
 * 그래서 축을 바꾸면서 부호도 함께 뒤집어야 한다.
 *
 *   조이스틱 위     -> 전진   : cmd.x = +joy.y
 *   조이스틱 오른쪽 -> 우측   : cmd.y = -joy.x
 *   yaw 오른쪽      -> 우회전 : cmd.yaw = -joy.x
 *
 * 로봇은 물리 단위 원시값(m/s, rad/s)을 받는다 (geometry_msgs/Twist).
 * 조이스틱 기울기 [-1, 1]을 물리 단위로 바꾸는 건 여기서 한다 (최대 기울기 = 최대 속도).
 */
const getJoystickVector = (
  value: IJoystickChangeValue,
  maxDistance: number,
) => {
  if (value.angle === undefined || value.distance === 0 || maxDistance <= 0) {
    return {
      x: 0,
      y: 0,
    };
  }

  const radians = (value.angle * Math.PI) / 180;
  const normalizedDistance = Math.min(value.distance / maxDistance, 1);

  return {
    x: normalizeAxisValue(Math.cos(radians) * normalizedDistance),
    y: normalizeAxisValue(Math.sin(radians) * normalizedDistance),
  };
};

type CommandChipProps = {
  label: string;
  value: number;
  unit: string;
  color: string;
  width: number;
  fontSize: number;
};

// 명령값 표시 chip. 고정 너비 + tabular-nums로 값이 바뀌어도 폭이 흔들리지 않는다
const CommandChip = ({
  label,
  value,
  unit,
  color,
  width,
  fontSize,
}: CommandChipProps) => (
  <Stack
    direction="row"
    sx={{
      width,
      px: 1.5,
      py: 0.25,
      borderRadius: 999,
      border: `1.5px solid ${color}`,
      bgcolor: alpha(color, 0.4),
      backdropFilter: "blur(4px)",
      color: "white",
      fontSize,
      fontVariantNumeric: "tabular-nums",
      whiteSpace: "nowrap",
      overflow: "hidden",
      justifyContent: "space-between",
      alignItems: "center",
      gap: 0.5,
    }}
  >
    <Typography sx={{ fontSize: "inherit", fontWeight: "bold" }}>
      {label}
    </Typography>
    <Typography sx={{ fontSize: "inherit" }}>
      {value.toFixed(2)} {unit}
    </Typography>
  </Stack>
);

const Control = () => {
  const {
    ros: { setCommand, setMode, stop, cancelNavGoal },
  } = useOutletContext<RootLayoutContext>();
  const theme = useTheme();
  const moveCommandRef = useRef<MoveCommand>({
    x: 0,
    y: 0,
    yaw: 0,
  });
  // 화면 표시용 명령값. 송신 주기에 맞춰 ref를 복사해 조이스틱 이벤트마다 리렌더되지 않게 한다
  const [displayCommand, setDisplayCommand] = useState<MoveCommand>(
    moveCommandRef.current,
  );
  // 모션 플래너 프로그램 종료 핸들 (MotionPlannerDrawer가 채움)
  const stopProgramRef = useRef<(() => void) | null>(null);

  const isSmallScreen = useMediaQuery(theme.breakpoints.down("sm"));
  const isMediumScreen = useMediaQuery(theme.breakpoints.down("md"));
  const isLargeScreen = useMediaQuery(theme.breakpoints.down("lg"));
  const joystickSize = isSmallScreen
    ? 40
    : isMediumScreen
      ? 70
      : isLargeScreen
        ? 100
        : 125;
  const joystickMaxDistance = joystickSize * 0.8;
  // StyledJoystick 전체 지름 = baseRadius * 2 → chip 너비는 그 70%
  const chipWidth = joystickSize * 2 * 0.7;
  const chipFontSize = Math.max(9, joystickSize * 0.13);

  const updateMoveCommand = useCallback(
    (nextCommand: Partial<MoveCommand>) => {
      moveCommandRef.current = {
        ...moveCommandRef.current,
        ...nextCommand,
      };
      setCommand(moveCommandRef.current);
    },
    [setCommand],
  );

  const handleMoveJoystickChange = useCallback(
    (value: IJoystickChangeValue) => {
      const { x, y } = getJoystickVector(value, joystickMaxDistance);

      // 수동 조작 시 프로그램 종료 (놓을 때의 0 입력은 무시)
      if (x !== 0 || y !== 0) stopProgramRef.current?.();
      updateMoveCommand({ x: y * JOY_VX_MAX, y: -x * JOY_VY_MAX });
    },
    [joystickMaxDistance, updateMoveCommand],
  );

  const handleYawJoystickChange = useCallback(
    (value: IJoystickChangeValue) => {
      const { x } = getJoystickVector(value, joystickMaxDistance);

      if (x !== 0) stopProgramRef.current?.();
      updateMoveCommand({ yaw: -x * JOY_WZ_MAX });
    },
    [joystickMaxDistance, updateMoveCommand],
  );

  useEffect(() => {
    const intervalId = window.setInterval(() => {
      setDisplayCommand(moveCommandRef.current);
    }, DISPLAY_INTERVAL_MS);

    return () => {
      window.clearInterval(intervalId);
      // 페이지 이탈(언마운트) 시 정지 명령. 블럭 프로그램은 MotionPlannerDrawer 언마운트로 함께 종료됨
      updateMoveCommand({ x: 0, y: 0, yaw: 0 });
    };
  }, [updateMoveCommand]);

  const handleStandUpClick = useCallback(() => {
    void setMode(LocomotionMode.STAND);
  }, [setMode]);

  const handleProneClick = useCallback(() => {
    void setMode(LocomotionMode.PASSIVE);
  }, [setMode]);

  // STOP 바 2단계. 터치: 프로그램 종료 + 정지(명령 0, STAND 요청, Nav2 목표 취소).
  // 왼쪽으로 바 너비 절반 이상 밀기: 소프트 정지(DAMPING) 1회 + Nav2 목표 취소.
  // DAMPING은 서 있는 52 kg 로봇을 주저앉히므로 터치만으로는 부르지 않는다
  const stopSlideRef = useRef<{ startX: number; fired: boolean } | null>(null);

  const handleStopPointerDown = useCallback(
    (e: PointerEvent<HTMLDivElement>) => {
      stopProgramRef.current?.();
      updateMoveCommand({ x: 0, y: 0, yaw: 0 });
      stop();
      // 바 밖으로 끌어도 move 이벤트를 계속 받는다
      e.currentTarget.setPointerCapture(e.pointerId);
      stopSlideRef.current = { startX: e.clientX, fired: false };
    },
    [updateMoveCommand, stop],
  );

  const handleStopPointerMove = useCallback(
    (e: PointerEvent<HTMLDivElement>) => {
      const slide = stopSlideRef.current;
      if (!slide || slide.fired) return;
      const width = e.currentTarget.getBoundingClientRect().width;
      if (slide.startX - e.clientX < width / 2) return;
      slide.fired = true;
      enqueueSnackbar("소프트 정지", { variant: "info" });
      void setMode(LocomotionMode.DAMPING);
      cancelNavGoal();
    },
    [setMode, cancelNavGoal],
  );

  const handleStopPointerEnd = useCallback(() => {
    stopSlideRef.current = null;
  }, []);

  return (
    <Stack
      sx={{
        width: "100vw",
        height: "100dvh",
        overflow: "hidden",
        p: {
          xs: 1,
          sm: 2,
          md: 4,
        },
      }}
    >
      {/* 카메라 */}
      <Stack
        sx={{
          width: "100%",
          height: "100%",
          position: "absolute",
          top: 0,
          left: 0,
          zIndex: -1,
          overflow: "hidden",
          justifyContent: "center",
          alignItems: "center",
          bgcolor: "#333333",
        }}
      >
        <CameraViewer />
      </Stack>

      {/* 헤더 */}
      <Header />

      {/* 메인 컨테이너 */}
      <Stack
        sx={{
          flex: 1,
          minHeight: 0,
        }}
      >
        {/* 상단 */}
        <Stack
          direction="row"
          sx={{
            justifyContent: "flex-end",
            pointerEvents: "none",
          }}
        >
          {/* 비상정지 슬라이더 */}
          <Stack
            direction="row"
            sx={{
              width: joystickSize * 1.25,
              height: {
                xs: "50px",
                md: "75px",
              },
              borderTopLeftRadius: "50px",
              borderBottomLeftRadius: "50px",
              alignItems: "center",
              color: "white",
              bgcolor: "red",
              pl: 1,
              position: "relative",
              pointerEvents: "auto",
              touchAction: "none",
              "&:after": {
                content: '""',
                position: "absolute",
                width: "100%",
                height: "100%",
                top: 0,
                right: "-100%",
                bgcolor: "inherit",
              },
            }}
            // 터치하면 정지(STAND + Nav2 취소), 왼쪽으로 밀면 소프트 정지
            onPointerDown={handleStopPointerDown}
            onPointerMove={handleStopPointerMove}
            onPointerUp={handleStopPointerEnd}
            onPointerCancel={handleStopPointerEnd}
          >
            <KeyboardDoubleArrowLeftRoundedIcon />
            <Typography
              variant="subtitle1"
              sx={{
                fontSize: {
                  xs: "100%",
                  md: "150%",
                },
                fontWeight: "bold",
              }}
            >
              STOP
            </Typography>
          </Stack>
        </Stack>

        {/* 하단 */}
        <Stack
          direction="row"
          spacing={{
            xs: 2,
            sm: 3,
            md: 5,
          }}
          useFlexGap
          sx={{
            flex: 1,
            alignItems: "flex-end",
          }}
        >
          {/* 좌측 조이스틱 */}
          <Stack spacing={2} sx={{ alignItems: "center" }}>
            <Stack spacing={0.5}>
              <CommandChip
                label="x"
                value={displayCommand.x}
                unit="m/s"
                color="#D32F4F"
                width={chipWidth}
                fontSize={chipFontSize}
              />
              <CommandChip
                label="y"
                value={displayCommand.y}
                unit="m/s"
                color="#2E7D32"
                width={chipWidth}
                fontSize={chipFontSize}
              />
            </Stack>
            <Box sx={{ pointerEvents: "auto" }}>
              <StyledJoystick
                baseRadius={joystickSize}
                controllerRadius={joystickSize * 0.4}
                onChange={handleMoveJoystickChange}
              />
            </Box>
          </Stack>

          {/* 메뉴 그룹 */}
          <Stack
            sx={{
              flex: 1,
              alignItems: "flex-start",
              mb: "24px",
            }}
          >
            <MenuButtonGroup>
              <MenuButton
                icon={<SvgIcon component={DogStandingSvg} inheritViewBox />}
                label="stand up"
                onClick={handleStandUpClick}
              />
              <MenuButton
                icon={<SvgIcon component={DogSittingSvg} inheritViewBox />}
                label="sit down"
                onClick={handleProneClick}
              />
            </MenuButtonGroup>
          </Stack>

          {/* 우측 조이스틱 */}
          <Stack spacing={2} sx={{ alignItems: "center" }}>
            <CommandChip
              label="yaw"
              value={(displayCommand.yaw * 180) / Math.PI}
              unit="°/s"
              color="#0071BC"
              width={chipWidth}
              fontSize={chipFontSize}
            />
            <Box sx={{ pointerEvents: "auto" }}>
              <StyledJoystick
                baseRadius={joystickSize}
                controllerRadius={joystickSize * 0.4}
                lockY
                onChange={handleYawJoystickChange}
              />
            </Box>
          </Stack>
        </Stack>

        <MotionPlannerDrawer
          onCommand={updateMoveCommand}
          stopRef={stopProgramRef}
        />
      </Stack>
    </Stack>
  );
};

export default Control;
