import { Box, Stack, Typography } from "@mui/material";
import { useEffect, useState } from "react";
import { useOutletContext } from "react-router-dom";
import type { RootLayoutContext } from "../router/RootLayout";

// twist_mux 출력 = 로봇이 실제로 받는 명령 (Nav2, 조이스틱 모두)
const CMD_VEL_TOPIC = "/cmd_vel";
const CMD_VEL_TYPE = "geometry_msgs/msg/Twist";
const NO_COMMAND_TIMEOUT_MS = 1000; // /cmd_vel은 명령이 있을 때만 나온다

type Twist = {
  linear: { x: number; y: number };
  angular: { z: number };
};

// 반올림한 뒤 부호를 붙인다 → "-0.00"이 나오지 않는다
const formatSigned = (value: number) => {
  const hundredths = Math.round(value * 100);
  return `${hundredths < 0 ? "-" : "+"}${(Math.abs(hundredths) / 100).toFixed(2)}`;
};

// 지도 위에 떠 있는 속도 명령 표시. 부모는 position: relative인 지도 영역
const CmdVelPanel = () => {
  const {
    ros: { subscribe, unsubscribe },
  } = useOutletContext<RootLayoutContext>();
  const [command, setCommand] = useState<Twist | null>(null); // null = 명령 없음

  useEffect(() => {
    let timer: number | undefined;
    subscribe<Twist>(CMD_VEL_TOPIC, CMD_VEL_TYPE, (msg) => {
      setCommand(msg);
      window.clearTimeout(timer);
      timer = window.setTimeout(() => setCommand(null), NO_COMMAND_TIMEOUT_MS);
    });
    return () => {
      window.clearTimeout(timer);
      unsubscribe(CMD_VEL_TOPIC);
    };
  }, [subscribe, unsubscribe]);

  const items = [
    { label: "전진", value: command?.linear.x ?? 0, unit: "m/s" },
    { label: "좌우", value: command?.linear.y ?? 0, unit: "m/s" },
    { label: "회전", value: command?.angular.z ?? 0, unit: "rad/s" },
  ];

  return (
    <Box
      sx={{
        position: "absolute",
        // 뷰어(scripts/web/style.css)의 제목줄, 지도 버튼, "내 위치 지정" 막대 바로 아래
        top: 228,
        left: 0,
        right: 0,
        // 뷰어는 861px부터 오른쪽에 설정 칸(280 + 간격 18)을 둔다 → 지도 칸의 가운데에 맞춘다
        "@media (min-width: 861px)": { right: 298 },
        display: "flex",
        justifyContent: "center",
        px: 3,
        pointerEvents: "none", // 클릭과 드래그는 아래 지도 뷰어로
      }}
    >
      <Stack
        direction="row"
        sx={{
          flexWrap: "wrap",
          justifyContent: "center",
          alignItems: "baseline",
          columnGap: 2.5,
          px: 2,
          py: 0.5,
          borderRadius: 2,
          bgcolor: "rgba(0, 0, 0, 0.65)",
          color: "white",
          opacity: command ? 1 : 0.5,
          whiteSpace: "nowrap",
        }}
      >
        {items.map(({ label, value, unit }) => (
          <Typography key={label} component="span">
            {label}{" "}
            <Box
              component="span"
              sx={{ fontSize: "1.75rem", fontWeight: "bold", fontVariantNumeric: "tabular-nums" }}
            >
              {formatSigned(value)}
            </Box>{" "}
            {unit}
          </Typography>
        ))}
        {/* 자리를 늘 차지해 숫자가 옆으로 밀리지 않는다 */}
        <Typography component="span" sx={{ visibility: command ? "hidden" : "visible" }}>
          명령 없음
        </Typography>
      </Stack>
    </Box>
  );
};

export default CmdVelPanel;
