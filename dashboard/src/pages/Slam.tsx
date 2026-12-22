import { Button, Stack, Typography } from "@mui/material";
import { useNavigate } from "react-router-dom";

// 2페이지: 3D SLAM·자율주행. 아직 자리만 있다
const Slam = () => {
  const navigate = useNavigate();

  return (
    <Stack
      spacing={2}
      sx={{
        width: "100vw",
        height: "100dvh",
        justifyContent: "center",
        alignItems: "center",
        bgcolor: "#333333",
        color: "white",
      }}
    >
      <Typography variant="h4" sx={{ fontWeight: "bold" }}>
        3D SLAM · 자율주행
      </Typography>
      <Typography variant="subtitle1">준비 중</Typography>
      <Button
        variant="contained"
        sx={{ borderRadius: "50px" }}
        onClick={() => navigate("/control")}
      >
        제어 화면으로
      </Button>
    </Stack>
  );
};

export default Slam;
