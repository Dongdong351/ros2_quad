import {
  Box,
  ButtonBase,
  IconButton,
  InputAdornment,
  Menu,
  MenuItem,
  Popover,
  Stack,
  SwipeableDrawer,
  TextField,
  Typography,
} from "@mui/material";
import { type RefObject, useEffect, useRef, useState } from "react";
import { useAtom } from "jotai";

import { motionBlocksAtom } from "../../states";
import type { MoveCommand } from "../../services/ros";

import {
  AddRounded as AddRoundedIcon,
  CloseRounded as CloseRoundedIcon,
  HourglassBottomRounded as HourglassBottomRoundedIcon,
  LoopRounded as LoopRoundedIcon,
  PauseRounded as PauseRoundedIcon,
  PlayArrowRounded as PlayArrowRoundedIcon,
  RefreshRounded as RefreshRoundedIcon,
  StopRounded as StopRoundedIcon,
  StraightRounded as StraightRoundedIcon,
} from "@mui/icons-material";

export type Block =
  | {
      id: string;
      type: "move";
      dx: number;
      dy: number;
      vx: number;
      vy: number;
      omega: number;
    }
  | { id: string; type: "rotate"; angle: number; omega: number }
  | { id: string; type: "wait"; sec: number };
type BlockType = Block["type"];
type Status = "idle" | "running" | "paused";

const BLOCK_META = {
  move: { label: "이동", Icon: StraightRoundedIcon, color: "primary.main" },
  rotate: { label: "회전", Icon: RefreshRoundedIcon, color: "success.main" },
  wait: {
    label: "대기",
    Icon: HourglassBottomRoundedIcon,
    color: "warning.main",
  },
} as const;

const createBlock = (type: BlockType): Block => {
  const id = crypto.randomUUID();
  // 보행 정책은 |(x, y)| <= 0.15 m/s를 0으로 본다 → 기본 속도는 그보다 크게
  if (type === "move") return { id, type, dx: 0, dy: 0, vx: 0.2, vy: 0.2, omega: 0 };
  if (type === "rotate") return { id, type, angle: 0, omega: 5 };
  return { id, type, sec: 1 };
};

const summary = (b: Block) =>
  b.type === "move"
    ? `${b.dx} / ${b.dy}` + (fieldValue(b, "omega") ? `
${b.omega}°/s` : "")
    : b.type === "rotate"
      ? `${b.angle}°`
      : `${b.sec}s`;

// 블럭 타입별 편집 필드
const FIELDS: Record<
  BlockType,
  { key: string; label: string; unit?: string }[]
> = {
  move: [
    { key: "dx", label: "x 거리", unit: "m" },
    { key: "dy", label: "y 거리", unit: "m" },
    { key: "vx", label: "x 속도", unit: "m/s" },
    { key: "vy", label: "y 속도", unit: "m/s" },
    { key: "omega", label: "yaw 각속도", unit: "°/s" },
  ],
  rotate: [
    { key: "angle", label: "각도", unit: "°" },
    { key: "omega", label: "각속도", unit: "°/s" },
  ],
  wait: [{ key: "sec", label: "대기 시간", unit: "s" }],
};

const ZERO_COMMAND: MoveCommand = { x: 0, y: 0, yaw: 0 };

// move 명령은 물리 단위 원시값 (x, y: m/s, yaw: rad/s). 제어기 상한은 services/ros.ts (±0.6, ±0.4, ±0.698)
// 플래너는 0.3 m/s, 30°/s로 사용 (조이스틱 상한은 Control/index.tsx)
export const VX_MAX = 0.3; // m/s (전진/후진 동일)
export const VY_MAX = 0.3; // m/s
const WZ_MAX_DEG = 30;
export const WZ_MAX = (WZ_MAX_DEG * Math.PI) / 180; // rad/s
const DEG_TO_RAD = Math.PI / 180;

// 속도 입력 상한 (초과분은 로봇에서 clamp → 시간 기반 거리 계산이 틀어짐)
const SPEED_MAX: Record<string, number> = {
  vx: VX_MAX,
  vy: VY_MAX,
  omega: Math.floor(WZ_MAX_DEG),
};

const fieldValue = (b: Block, key: string) =>
  Number((b as Record<string, unknown>)[key] ?? 0);

const axisTime = (dist: number, speed: number) =>
  dist === 0 ? 0 : Math.abs(dist) / speed;

/**
 * 블럭 시작 후 t초 시점의 명령과 블럭 총 소요 시간.
 * - 이동: 축별(x, y) 시간 = |거리| / 속도. 축마다 자기 시간 동안만 속도 송신, 블럭 시간 = 긴 쪽
 *   yaw 각속도(부호 = 방향)는 블럭 시간 내내 송신
 * - 회전: 시간 = |각도| / 각속도
 * - 대기: 정지 명령으로 sec초
 * ponytail: 로봇 측 slew limiter(가감속 제한) 때문에 실제 이동량은 약간 짧음. 정밀 필요 시 odometry 피드백으로 교체
 */
const blockCommand = (b: Block, t: number) => {
  if (b.type === "move") {
    const tx = axisTime(b.dx, b.vx);
    const ty = axisTime(b.dy, b.vy);
    return {
      duration: Math.max(tx, ty),
      cmd: {
        x: t < tx ? Math.sign(b.dx) * b.vx : 0,
        y: t < ty ? Math.sign(b.dy) * b.vy : 0,
        // 구버전 저장 블럭엔 omega 없음 → fieldValue가 0으로 처리
        yaw: fieldValue(b, "omega") * DEG_TO_RAD,
      },
    };
  }
  if (b.type === "rotate")
    return {
      duration: axisTime(b.angle, b.omega),
      cmd: { x: 0, y: 0, yaw: Math.sign(b.angle) * b.omega * DEG_TO_RAD },
    };
  return { duration: b.sec, cmd: ZERO_COMMAND };
};

const EXEC_TICK_MS = 20;

// 값 검증: 에러 메시지 반환 (유효하면 null). 목적 = 아무 동작 없는 블럭 방지
// - 대기: ≥ 0.1s
// - 이동: x, y 중 하나는 ≠ 0 (음수 허용). 속도는 거리가 있는 축만 > 0. yaw 각속도는 음수 허용
// - 회전: 각도 ≠ 0 (음수 허용), 각속도 > 0
const fieldError = (b: Block, key: string): string | null => {
  const v = fieldValue(b, key);
  if (Number.isNaN(v)) return "숫자 입력";
  if (b.type === "wait") return v >= 0.1 ? null : "0.1 이상 입력";
  if (b.type === "rotate" && key === "angle")
    return v !== 0 ? null : "0이 아닌 값 입력";
  if (key === "dx" || key === "dy")
    return fieldValue(b, "dx") !== 0 || fieldValue(b, "dy") !== 0
      ? null
      : "x, y 모두 0 불가";
  if (b.type === "move" && key === "omega")
    return Math.abs(v) > SPEED_MAX.omega ? `최대 ±${SPEED_MAX.omega}` : null;
  // 속도(vx, vy, 회전 블럭 omega). 회전 블럭 각속도는 항상 > 0
  const dist =
    key === "vx"
      ? fieldValue(b, "dx")
      : key === "vy"
        ? fieldValue(b, "dy")
        : 1;
  if (dist !== 0 && v <= 0) return "0보다 큰 값 입력";
  return v > SPEED_MAX[key] ? `최대 ${SPEED_MAX[key]}` : null;
};

const isBlockValid = (b: Block) =>
  FIELDS[b.type].every(({ key }) => !fieldError(b, key));

// 스피너 하한: 대기 0.1, 속도 0, 거리/각도/이동 블럭 yaw 각속도는 음수 허용
const fieldMin = (type: BlockType, key: string) =>
  type === "wait"
    ? 0.1
    : key.startsWith("v") || (key === "omega" && type === "rotate")
      ? 0
      : undefined;

const BLOCK_SIZE = 96;

// 추가 메뉴 / 편집 Popover 공통: 블럭 위쪽, 왼쪽 정렬
const POPUP_ANCHOR = { vertical: "top", horizontal: "left" } as const;
const POPUP_TRANSFORM = { vertical: "bottom", horizontal: "left" } as const;

// 추가 메뉴 / 편집 Popover 공통: Drawer 블럭 뷰와 같은 다크 톤
const POPUP_PAPER_SX = {
  mb: 1, // 블럭과 간격
  bgcolor: "#333", // grey.800(#424242)과 grey.900(#212121) 사이
  color: "common.white",
  border: "1px solid",
  borderColor: "grey.700",
  borderRadius: 2,
  colorScheme: "dark", // number input 스피너 등 네이티브 컨트롤 다크 처리
} as const;

type MotionPlannerDrawerProps = {
  /** 현재 송신할 move 명령 갱신 (송신은 Control의 주기 루프가 담당) */
  onCommand: (command: MoveCommand) => void;
  /** 외부(조이스틱, STOP 슬라이더)에서 프로그램을 종료하기 위한 핸들. Drawer가 채움 */
  stopRef: RefObject<(() => void) | null>;
};

// Drawer는 keepMounted → 닫혀도 실행 루프 유지. 종료는 정지 버튼 또는 stopRef 호출
const MotionPlannerDrawer = ({
  onCommand,
  stopRef,
}: MotionPlannerDrawerProps) => {
  const [open, setOpen] = useState(false);
  const [blocks, setBlocks] = useAtom(motionBlocksAtom);
  const [status, setStatus] = useState<Status>("idle");
  const [activeIndex, setActiveIndex] = useState<number | null>(null);
  const [editing, setEditing] = useState<{
    id: string;
    anchor: HTMLElement;
  } | null>(null);
  const [addAnchor, setAddAnchor] = useState<HTMLElement | null>(null);
  const blockRefs = useRef<(HTMLElement | null)[]>([]);
  // 실행 진행 상태: 일시정지 후 재개 시 이어서 실행
  const runRef = useRef({ index: 0, elapsed: 0, last: 0 });
  // 루프 토글. 실행 루프는 ref로 읽음 → 토글해도 interval 재시작(정지 명령 끼어듦) 없음
  const [loop, setLoop] = useState(false);
  const loopRef = useRef(loop);
  loopRef.current = loop;

  const locked = status !== "idle"; // 실행 중 편집 금지
  const editingBlock = blocks.find((b) => b.id === editing?.id);
  const allValid = blocks.every(isBlockValid);

  // 실행 중 블럭을 화면 중앙으로 스크롤
  useEffect(() => {
    if (activeIndex === null) return;
    blockRefs.current[activeIndex]?.scrollIntoView({
      inline: "center",
      block: "nearest",
      behavior: "smooth",
    });
  }, [activeIndex]);

  const updateBlock = (id: string, key: string, value: number) =>
    setBlocks((prev) =>
      prev.map((b) => (b.id === id ? ({ ...b, [key]: value } as Block) : b)),
    );

  // 순차 실행 루프. running 아닐 때(일시정지/정지/종료/언마운트)는 cleanup이 정지 명령 송신
  useEffect(() => {
    if (status !== "running") return;
    const run = runRef.current;
    run.last = performance.now();

    const id = window.setInterval(() => {
      const now = performance.now();
      run.elapsed += (now - run.last) / 1000;
      run.last = now;

      const { cmd, duration } = blockCommand(blocks[run.index], run.elapsed);
      if (run.elapsed < duration) return onCommand(cmd);

      // 다음 블럭 (초과 시간은 이월)
      run.elapsed -= duration;
      run.index += 1;
      if (run.index >= blocks.length) {
        // 루프 중이면 처음으로. 마지막 블럭 도중 해제 시 그 블럭 끝내고 여기서 종료
        if (loopRef.current) {
          run.index = 0;
          setActiveIndex(0);
          return;
        }
        setStatus("idle");
        setActiveIndex(null);
        return;
      }
      setActiveIndex(run.index);
    }, EXEC_TICK_MS);

    return () => {
      window.clearInterval(id);
      onCommand(ZERO_COMMAND);
    };
  }, [status, blocks, onCommand]);

  const handlePlayPause = () => {
    if (status === "running") return setStatus("paused");
    if (status === "idle") {
      if (blocks.length === 0 || !allValid) return;
      runRef.current = { index: 0, elapsed: 0, last: 0 };
      setActiveIndex(0);
    }
    setStatus("running");
  };

  const handleStop = () => {
    setStatus("idle");
    setActiveIndex(null);
  };

  // handleStop은 setter만 사용 → 마운트 시 1회 등록으로 충분
  // 외부(조이스틱, 슬라이더) 개입 시 루프도 해제
  useEffect(() => {
    stopRef.current = () => {
      setLoop(false);
      handleStop();
    };
    return () => {
      stopRef.current = null;
    };
  }, [stopRef]);

  return (
    <SwipeableDrawer
      anchor="bottom"
      open={open}
      onClose={() => setOpen(false)}
      onOpen={() => setOpen(true)}
      swipeAreaWidth={60}
      disableSwipeToOpen={false}
      keepMounted
      allowSwipeInChildren // 닫힘 상태 Paper pointer-events: none 방지 → 핸들 hover/swipe 가능
      slotProps={{ paper: { sx: { overflow: "visible" } } }}
    >
      {/* 핸들 */}
      <Box
        sx={{
          width: "180px",
          height: "64px",
          position: "absolute",
          visibility: "visible",
          top: "-64px",
          left: "50%",
          transform: "translateX(-50%)",
          cursor: "pointer",
          "&::before": {
            content: '""',
            position: "absolute",
            inset: 0,
            bgcolor: (theme) => theme.palette.primary.main,
            borderRadius: "16px 16px 0 0",
            // 바깥 테두리: spread shadow (IconButton hover 배경색)
            boxShadow: (theme) => `0 0 0 8px ${theme.palette.action.hover}`,
            clipPath: "inset(-8px -8px 0 -8px)", // Drawer와 맞닿는 아래쪽 shadow 제거
            transform: "perspective(60px) rotateX(20deg)",
            transformOrigin: "bottom",
          },
          "&::after": {
            content: '""',
            position: "absolute",
            top: "calc(50% + 8px)", // 위쪽 여백 확보용 하향 오프셋
            left: "50%",
            transform: "translate(-50%, calc(-50% - 5px))", // 두 줄 묶음을 중앙 정렬
            width: "64px",
            height: "4px",
            borderRadius: "2px",
            bgcolor: "common.white",
            boxShadow: "0 10px 0 white", // 두 번째 줄 = 10px 아래 복제
          },
        }}
        onClick={() => setOpen((prev) => !prev)}
      />

      {/* 컨테이너 */}
      <Stack
        sx={{
          width: "100%",
          height: "300px",
          p: 2,
          gap: 2,
          bgcolor: "grey.900",
          borderTop: "4px solid",
          borderColor: "primary.main", // 핸들과 이어지는 상단 라인
        }}
      >
        {/* 블럭 뷰 */}
        <Stack
          direction="row"
          sx={{
            flex: 1,
            gap: 3,
            p: 2, // 활성 블럭 scale, 삭제 버튼(top:-8) 잘림 방지
            alignItems: "center",
            bgcolor: "grey.800",
            border: "1px solid",
            borderColor: "grey.700",
            borderRadius: 2,
            overflowX: "auto",
            overflowY: "hidden",
          }}
        >
          {blocks.map((block, i) => {
            const { Icon, color } = BLOCK_META[block.type];
            const isActive = i === activeIndex;
            const isDone = activeIndex !== null && i < activeIndex;
            return (
              <Box key={block.id} sx={{ position: "relative", flexShrink: 0 }}>
                <ButtonBase
                  ref={(el) => {
                    blockRefs.current[i] = el;
                  }}
                  disabled={locked}
                  onClick={(e) =>
                    setEditing({ id: block.id, anchor: e.currentTarget })
                  }
                  sx={{
                    width: BLOCK_SIZE,
                    height: BLOCK_SIZE,
                    flexDirection: "column",
                    gap: 0.5,
                    borderRadius: 2,
                    bgcolor: color,
                    color: "common.white",
                    border: "4px solid",
                    borderColor: isActive
                      ? "common.white"
                      : isBlockValid(block)
                        ? "transparent"
                        : "error.main", // 잘못된 값 → 빨간 테두리
                    transform: isActive ? "scale(1.08)" : "none",
                    opacity: isDone ? 0.4 : 1,
                    transition:
                      "transform 0.2s, opacity 0.2s, border-color 0.2s",
                  }}
                >
                  <Icon sx={{ fontSize: "2.5rem" }} />
                  <Typography
                    variant="body2"
                    sx={{
                      fontWeight: 700,
                      whiteSpace: "pre-line", // 이동 블럭 yaw 줄바꿈
                      lineHeight: 1.2,
                    }}
                  >
                    {summary(block)}
                  </Typography>
                </ButtonBase>

                {/* 삭제 */}
                {!locked && (
                  <IconButton
                    size="small"
                    onClick={() =>
                      setBlocks((prev) => prev.filter((b) => b.id !== block.id))
                    }
                    sx={{
                      position: "absolute",
                      top: -8,
                      right: -8,
                      p: 0.25,
                      bgcolor: "background.paper",
                      boxShadow: 1,
                      "&:hover": { bgcolor: "background.paper" },
                    }}
                  >
                    <CloseRoundedIcon fontSize="small" />
                  </IconButton>
                )}
              </Box>
            );
          })}

          {/* 블럭 추가 */}
          <ButtonBase
            disabled={locked}
            onClick={(e) => setAddAnchor(e.currentTarget)}
            sx={{
              width: BLOCK_SIZE,
              height: BLOCK_SIZE,
              flexShrink: 0,
              borderRadius: 2,
              border: "2px dashed",
              borderColor: "grey.500",
              color: "grey.400",
              opacity: locked ? 0.4 : 1,
            }}
          >
            <AddRoundedIcon sx={{ fontSize: "2.5rem" }} />
          </ButtonBase>
        </Stack>

        {/* 재생 컨트롤 */}
        <Stack
          direction="row"
          sx={{
            justifyContent: "center",
            gap: 2,
            pt: 2,
            pb: 2, // 화면 하단 가장자리와 거리 확보 → 터치 용이
            borderTop: "1px solid",
            borderColor: "grey.700",
            "& .MuiIconButton-root": {
              border: "2px solid",
              borderColor: "currentColor",
            },
            "& .Mui-disabled": { color: "grey.600" }, // 어두운 배경에서 disabled 버튼 가시성
          }}
        >
          <IconButton
            color="primary"
            size="large"
            disabled={blocks.length === 0 || (status === "idle" && !allValid)}
            onClick={handlePlayPause}
          >
            {status === "running" ? (
              <PauseRoundedIcon fontSize="large" />
            ) : (
              <PlayArrowRoundedIcon fontSize="large" />
            )}
          </IconButton>
          <IconButton
            color="error"
            size="large"
            disabled={!locked}
            onClick={handleStop}
          >
            <StopRoundedIcon fontSize="large" />
          </IconButton>
          <IconButton
            color="info"
            size="large"
            aria-pressed={loop}
            onClick={() => setLoop((prev) => !prev)}
            sx={
              loop
                ? {
                    bgcolor: "info.main",
                    color: "common.white",
                    borderColor: "info.main !important",
                    "&:hover": { bgcolor: "info.dark" },
                  }
                : { color: "grey.500" }
            }
          >
            <LoopRoundedIcon fontSize="large" />
          </IconButton>
        </Stack>
      </Stack>

      {/* 블럭 종류 선택 메뉴 */}
      <Menu
        anchorEl={addAnchor}
        open={!!addAnchor}
        onClose={() => setAddAnchor(null)}
        anchorOrigin={POPUP_ANCHOR}
        transformOrigin={POPUP_TRANSFORM}
        slotProps={{
          paper: {
            sx: {
              ...POPUP_PAPER_SX,
              "& .MuiMenuItem-root:hover": { bgcolor: "grey.700" },
            },
          },
        }}
      >
        {(Object.keys(BLOCK_META) as BlockType[]).map((type) => {
          const { label, Icon } = BLOCK_META[type];
          return (
            <MenuItem
              key={type}
              onClick={() => {
                setBlocks((prev) => [...prev, createBlock(type)]);
                setAddAnchor(null);
              }}
            >
              <Icon sx={{ mr: 1, color: BLOCK_META[type].color }} />
              {label}
            </MenuItem>
          );
        })}
      </Menu>

      {/* 파라미터 편집 */}
      <Popover
        open={!!editingBlock}
        anchorEl={editing?.anchor}
        onClose={() => setEditing(null)}
        anchorOrigin={POPUP_ANCHOR}
        transformOrigin={POPUP_TRANSFORM}
        slotProps={{
          paper: {
            sx: {
              ...POPUP_PAPER_SX,
              // 상단 색띠 = Paper 배경(블럭 색), 내부 컨테이너가 8px 아래에서 덮음
              // → 색띠 바깥 모서리는 Paper radius, 안쪽 모서리는 컨테이너 radius
              borderTop: "none",
              overflow: "hidden",
              bgcolor: editingBlock
                ? BLOCK_META[editingBlock.type].color
                : POPUP_PAPER_SX.bgcolor,
            },
          },
        }}
      >
        {editingBlock && (
          <Stack
            sx={{
              mt: "8px", // 색띠 높이
              bgcolor: POPUP_PAPER_SX.bgcolor,
              borderRadius: "6px 6px 0 0", // 색띠 아래 안쪽 모서리 살짝 둥글게
              p: 2,
              gap: 1.5,
              width: 180,
              // 다크 배경용 TextField
              "& .MuiInputBase-root": { color: "common.white" },
              "& .MuiInputLabel-root:not(.Mui-focused):not(.Mui-error)": {
                color: "grey.400",
              },
              "& .MuiInputAdornment-root .MuiTypography-root": {
                color: "grey.400",
              },
              "& .MuiOutlinedInput-notchedOutline": { borderColor: "grey.600" },
              "& .MuiOutlinedInput-root:hover:not(.Mui-focused):not(.Mui-error) .MuiOutlinedInput-notchedOutline":
                { borderColor: "grey.400" },
            }}
          >
            <Stack direction="row" sx={{ alignItems: "center", gap: 1 }}>
              {(() => {
                const { Icon, color } = BLOCK_META[editingBlock.type];
                return <Icon sx={{ color, fontSize: "1.5em" }} />; // 글자 높이(line-height 1.5)에 맞춤
              })()}
              <Typography sx={{ fontWeight: 700 }}>
                {BLOCK_META[editingBlock.type].label}
              </Typography>
            </Stack>
            {FIELDS[editingBlock.type].map(({ key, label, unit }) => {
              const value = fieldValue(editingBlock, key);
              const error = fieldError(editingBlock, key);
              return (
                <TextField
                  key={key}
                  label={label}
                  type="number"
                  size="small"
                  value={value}
                  error={!!error}
                  helperText={error}
                  onChange={(e) =>
                    updateBlock(editingBlock.id, key, Number(e.target.value))
                  }
                  slotProps={{
                    htmlInput: {
                      step: { move: 0.1, rotate: 1, wait: 0.5 }[
                        editingBlock.type
                      ],
                      min: fieldMin(editingBlock.type, key),
                    },
                    input: unit
                      ? {
                          endAdornment: (
                            <InputAdornment position="end">
                              {unit}
                            </InputAdornment>
                          ),
                        }
                      : undefined,
                  }}
                />
              );
            })}
          </Stack>
        )}
      </Popover>
    </SwipeableDrawer>
  );
};

export default MotionPlannerDrawer;
