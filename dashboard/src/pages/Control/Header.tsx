import { Box, Button, Stack, Typography } from "@mui/material";
import { useAtomValue } from "jotai";
import { useCallback, useState } from "react";
import { useNavigate, useOutletContext } from "react-router-dom";
import type { RootLayoutContext } from "../../router/RootLayout";
import {
  LocomotionMode,
  STATE_ERROR,
  STATE_NAMES,
} from "../../services/ros";
import { quadStateAtom } from "../../states";

import { WifiRounded as WifiRoundedIcon } from "@mui/icons-material";

const Header = () => {
  const {
    ros: { setMode },
  } = useOutletContext<RootLayoutContext>();
  const navigate = useNavigate();
  const [batteryLevel] = useState(80); // 배터리 잔량 상태
  const quadState = useAtomValue(quadStateAtom);
  const isError = quadState?.state === STATE_ERROR;

  const getBatteryColor = useCallback((batteryLevel: number) => {
    if (batteryLevel >= 50) {
      return "#41d054";
    } else if (batteryLevel >= 20) {
      return "#f7941d";
    } else {
      return "#e22253";
    }
  }, []);

  return (
    <Stack
      direction="row"
      spacing={2}
      useFlexGap
      sx={{
        height: {
          xs: "42px",
          md: "64px",
        },
        alignItems: "center",
        color: "white",
        mb: {
          xs: 1,
          md: 2,
        },
      }}
    >
      {/* 배터리 잔량 표시 */}
      <Stack
        sx={{
          height: "75%",
          maxHeight: "60px",
          aspectRatio: "2/1",
          justifyContent: "center",
          borderRadius: 1,
          boxShadow: "0 0 0 3px white inset",
          borderWidth: {
            xs: "3px",
            md: "4px",
          },
          position: "relative",

          // 배터리 상단 돌출부
          "&:after": {
            content: '""',
            position: "absolute",
            width: {
              xs: "3px",
              md: "4px",
            },
            height: "50%",
            top: "25%",
            right: {
              xs: "-3px",
              md: "-4px",
            },
            borderTopRightRadius: "2px",
            borderBottomRightRadius: "2px",
            bgcolor: "white",
          },

          // 배터리 잔량 표시
          "&:before": {
            content: '""',
            position: "absolute",
            width: {
              xs: `calc((100% - 10px) * ${batteryLevel / 100})`,
              md: `calc((100% - 12px) * ${batteryLevel / 100})`,
            },
            height: {
              xs: "calc(100% - 10px)",
              md: "calc(100% - 12px)",
            },
            top: {
              xs: "5px",
              md: "6px",
            },
            left: {
              xs: "5px",
              md: "6px",
            },
            borderRadius: "1px",
            bgcolor: getBatteryColor(batteryLevel),
          },
        }}
      >
        <Typography
          variant="subtitle1"
          sx={{
            ml: {
              xs: "0.5em",
              sm: "0.75em",
              md: "1em",
            },
            fontWeight: "bold",
            zIndex: 1,
            textShadow: `
                0.5px 0.5px 2px black,
                0.5px -0.5px 2px black,
                -0.5px 0.5px 2px black,
                -0.5px -0.5px 2px black
            `,
          }}
        >
          {batteryLevel}%
        </Typography>
      </Stack>

      {/* 온도 표시 */}
      <Stack
        sx={{
          height: "100%",
          aspectRatio: "1/1",
          justifyContent: "center",
          alignItems: "center",
          borderRadius: 2,
          bgcolor: "#333333",
        }}
      >
        <Typography
          variant="subtitle1"
          sx={{
            fontWeight: "bold",
          }}
        >
          25°C
        </Typography>
      </Stack>

      {/* 여백 */}
      <Box
        sx={{
          display: "flex",
          flex: 1,
        }}
      />

      {/* 2페이지(SLAM)로. rosbridge 연결은 그대로 */}
      <Button
        variant="contained"
        color="inherit"
        sx={{
          color: "white",
          bgcolor: "#333333",
          borderRadius: "50px",
          fontWeight: "bold",
          flexShrink: 0,
        }}
        onClick={() => navigate("/slam")}
      >
        3D SLAM
      </Button>

      {/* 통신 속도 */}
      <Stack
        direction="row"
        spacing={1}
        useFlexGap
        sx={{
          maxHeight: "52px",
          justifyContent: "center",
          alignItems: "center",
          borderRadius: "50px",
          bgcolor: "#333333",
          p: 0.5,
          px: 2,
        }}
      >
        <WifiRoundedIcon fontSize="medium" />
        <Typography variant="subtitle1" sx={{ fontWeight: "bold" }}>
          500mb/s
        </Typography>
      </Stack>

      {/* 로봇 상태 (/quad_state). ERROR면 정지 사유와 해제 버튼 */}
      <Stack
        direction="row"
        spacing={1}
        useFlexGap
        sx={{
          maxHeight: "52px",
          maxWidth: "50%",
          justifyContent: "center",
          alignItems: "center",
          borderRadius: "50px",
          bgcolor: isError ? "#e22253" : "#333333",
          p: 0.5,
          px: 2,
        }}
      >
        <Typography
          variant="subtitle1"
          sx={{ fontWeight: "bold", whiteSpace: "nowrap" }}
        >
          {quadState ? (STATE_NAMES[quadState.state] ?? quadState.state) : "-"}
        </Typography>
        {isError && (
          <>
            <Typography
              variant="body2"
              noWrap
              title={quadState.last_stop_detail}
              sx={{ minWidth: 0 }}
            >
              {quadState.last_stop_detail}
            </Typography>
            <Button
              variant="contained"
              color="inherit"
              size="small"
              sx={{ color: "black", borderRadius: "50px", flexShrink: 0 }}
              onClick={() => void setMode(LocomotionMode.CLEAR)}
            >
              CLEAR
            </Button>
          </>
        )}
      </Stack>
    </Stack>
  );
};

export default Header;
