import { Box, Button, Stack, Typography } from "@mui/material";
import { useAtomValue } from "jotai";
import { useNavigate } from "react-router-dom";
import CmdVelPanel from "../components/CmdVelPanel";
import { ipAtom } from "../states";

// scripts/map_viewer.py 포트
const VIEWER_PORT = 8768;

// 2페이지: 3D 지도 뷰어(scripts/map_viewer.py)를 그대로 띄운다. 클릭 목표는 뷰어가 Nav2로 보낸다
const Slam = () => {
  const navigate = useNavigate();
  const ip = useAtomValue(ipAtom);

  return (
    <Stack sx={{ width: "100vw", height: "100dvh", bgcolor: "#333333", color: "white" }}>
      <Stack direction="row" spacing={2} useFlexGap sx={{ alignItems: "center", px: 2, py: 1, flexWrap: "wrap" }}>
        <Typography variant="h6" sx={{ fontWeight: "bold" }}>
          3D SLAM · 자율주행
        </Typography>
        <Typography variant="body2" sx={{ flex: 1, minWidth: 0, opacity: 0.8 }}>
          뷰어는 bringup과 함께 켜진다. 목표: "지도 클릭으로 목표 주기" 체크 → 지도 클릭 → "보내기". 위치: 자동 탐색이
          끝난 뒤 "내 위치 지정" → 로봇 위치를 누른 채 바라보는 방향으로 드래그 → "이 위치로 지정". 제어 화면의 STOP이
          Nav2를 멈춘다
        </Typography>
        <Button variant="contained" sx={{ borderRadius: "50px" }} onClick={() => navigate("/control")}>
          제어 화면으로
        </Button>
      </Stack>
      <Box sx={{ flex: 1, minHeight: 0, position: "relative" }}>
        <iframe
          title="3D 지도 뷰어"
          src={`http://${ip}:${VIEWER_PORT}/?live`}
          style={{ display: "block", width: "100%", height: "100%", border: 0 }}
        />
        <CmdVelPanel />
      </Box>
    </Stack>
  );
};

export default Slam;
