import { Button, Stack, Typography } from "@mui/material";
import { useAtomValue } from "jotai";
import { useNavigate } from "react-router-dom";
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
          뷰어를 ./scripts/map_viewer.sh --bind 0.0.0.0 --goals 로 켜고 "지도 클릭으로 목표 주기" 체크 → 지도 클릭 →
          "보내기". 제어 화면 조이스틱이 항상 우선한다
        </Typography>
        <Button variant="contained" sx={{ borderRadius: "50px" }} onClick={() => navigate("/control")}>
          제어 화면으로
        </Button>
      </Stack>
      <iframe
        title="3D 지도 뷰어"
        src={`http://${ip}:${VIEWER_PORT}/?live`}
        style={{ flex: 1, width: "100%", border: 0 }}
      />
    </Stack>
  );
};

export default Slam;
