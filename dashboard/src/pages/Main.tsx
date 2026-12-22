import {
  Box,
  Button,
  Container,
  Stack,
  TextField,
  Typography,
} from "@mui/material";
import { createTheme, ThemeProvider } from "@mui/material/styles";
import RobotImage from "../assets/robot.webp";
import { theme } from "../utils/theme";
import { useAtom } from "jotai";
import { ipAtom, rosbridgePortAtom } from "../states";
import { useCallback, useState } from "react";
import { enqueueSnackbar } from "notistack";
import { useOutletContext } from "react-router-dom";
import type { RootLayoutContext } from "../router/RootLayout";

const mainDarkTheme = createTheme({
  palette: {
    mode: "dark",
    primary: {
      main: theme.palette.primary.main,
      dark: theme.palette.primary.dark,
      light: theme.palette.primary.light,
    },
    secondary: {
      main: theme.palette.secondary.main,
      light: theme.palette.secondary.light,
    },
  },
  typography: theme.typography,
  shape: theme.shape,
  components: theme.components,
});

const Main = () => {
  const {
    ros: { connect },
  } = useOutletContext<RootLayoutContext>();

  const [ip, setIp] = useAtom(ipAtom);
  const [rosbridgePort, setRosbridgePort] = useAtom(rosbridgePortAtom);
  const [isConnecting, setIsConnecting] = useState(false);

  const handleIpChange = useCallback(
    (e: React.ChangeEvent<HTMLInputElement>) => {
      setIp(e.target.value);
    },
    [setIp],
  );

  const handleRosbridgePortChange = useCallback(
    (e: React.ChangeEvent<HTMLInputElement>) => {
      setRosbridgePort(e.target.value);
    },
    [setRosbridgePort],
  );

  const handleGoButtonClick = useCallback(async () => {
    setIsConnecting(true);
    try {
      await connect();
    } catch (err) {
      enqueueSnackbar("로봇 연결에 실패했습니다.", {
        variant: "error",
      });
      console.error("Failed to connect to the robot:", err);
    } finally {
      setIsConnecting(false);
    }
  }, [connect]);

  return (
    <ThemeProvider theme={mainDarkTheme}>
      <Box
        sx={{
          position: "relative",
          overflow: "hidden",
          isolation: "isolate",
          bgcolor: "#17191b",
          background:
            "radial-gradient(ellipse at 50%, rgba(128, 136, 144, 0.32) 0%, rgba(68, 74, 80, 0.24) 30%, rgba(24, 27, 30, 0.85) 75%, #151719 100%), linear-gradient(to bottom, #292d31 0%, #34393e 46%, #25292d 70%, #17191b 100%)",
          "&::before": {
            content: '""',
            position: "absolute",
            inset: 0,
            pointerEvents: "none",
            background:
              "radial-gradient(ellipse at center, transparent 36%, rgba(0, 0, 0, 0.28) 76%, rgba(0, 0, 0, 0.58) 100%)",
            zIndex: 0,
          },
          "&::after": {
            content: '""',
            position: "absolute",
            left: "8%",
            right: "8%",
            bottom: "5%",
            height: "32%",
            pointerEvents: "none",
            background:
              "radial-gradient(ellipse at center, rgba(150, 155, 160, 0.16), transparent 70%)",
            filter: "blur(28px)",
            zIndex: 0,
          },
        }}
      >
        <Container
          maxWidth="lg"
          sx={{
            display: "flex",
            height: "100dvh",
          }}
        >
          <Stack
            direction="row"
            spacing={10}
            sx={{
              width: "100%",
              py: 2,
              position: "relative",
              zIndex: 1,
            }}
          >
            {/* 4족 로봇 이미지 */}
            <Box
              sx={{
                width: {
                  xs: "45%",
                },
                maxWidth: {
                  xs: "500px",
                  lg: "600px",
                },
                aspectRatio: "16/9",
                position: "relative",
                flexShrink: 0,
                alignSelf: "center",
                "&::before": {
                  content: '""',
                  position: "absolute",
                  left: "9%",
                  right: "9%",
                  bottom: "9%",
                  height: "20%",
                  background:
                    "radial-gradient(ellipse at center, rgba(0, 0, 0, 0.62) 0%, rgba(0, 0, 0, 0.32) 42%, transparent 72%), radial-gradient(ellipse at center, rgba(122, 128, 134, 0.16) 0%, transparent 68%)",
                  filter: "blur(18px)",
                  transform: "scaleX(1.08)",
                  zIndex: 0,
                },
                "&::after": {
                  content: '""',
                  position: "absolute",
                  inset: 0,
                  backgroundImage: `url(${RobotImage})`,
                  backgroundSize: "contain",
                  backgroundPosition: "center",
                  backgroundRepeat: "no-repeat",
                  filter:
                    "brightness(0.88) contrast(1.08) saturate(0.9) drop-shadow(0 24px 22px rgba(0, 0, 0, 0.46))",
                  zIndex: 1,
                },
              }}
            />

            {/* 우측 조작 컨테이너 */}
            <Stack
              spacing={3}
              sx={{
                flex: 1,
                justifyContent: "center",
              }}
            >
              {/* IP 입력란 */}
              <TextField
                variant="filled"
                label="IP"
                value={ip}
                onChange={handleIpChange}
              />

              {/* rosbridge port 입력란 */}
              <TextField
                variant="filled"
                label="ROSBRIDGE PORT"
                value={rosbridgePort}
                onChange={handleRosbridgePortChange}
              />

              {/* 구동 버튼 */}
              <Button
                variant="contained"
                fullWidth
                loading={isConnecting}
                sx={{
                  borderRadius: "50px",
                }}
                onClick={handleGoButtonClick}
              >
                <Typography variant="h4">GO !</Typography>
              </Button>
            </Stack>
          </Stack>
        </Container>
      </Box>

      {/* 프로그램 버전 */}
      <Typography
        variant="caption"
        sx={{
          position: "absolute",
          bottom: 4,
          left: 4,
          color: "white",
        }}
      >
        version | v0.1.1
      </Typography>
    </ThemeProvider>
  );
};

export default Main;
