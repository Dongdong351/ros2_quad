import { Box, Stack, useTheme } from "@mui/material";
import Joystick, { IJoystickProps } from "rc-joystick";
import { useMemo } from "react";

const StyledJoystick = (props: IJoystickProps) => {
  const { baseRadius, controllerRadius, ...others } = props;

  const theme = useTheme();

  const scaledBaseRadius = useMemo(() => {
    if (baseRadius) {
      return baseRadius * 0.8;
    }
    return undefined;
  }, [baseRadius]);

  const scaledControllerRadius = useMemo(() => {
    if (controllerRadius) {
      return controllerRadius * 0.8;
    }
    return undefined;
  }, [controllerRadius]);

  return (
    <Stack
      sx={{
        p: `calc(${baseRadius}px * 0.2)`,
        background: "rgba(0, 0, 0, 0.15)",
        borderRadius: "50%",
        position: "relative",
        "& .react-joystick": {
          background: "rgba(0, 0, 0, 0.2)",
          border: "none",
          boxShadow: "none",
        },
        "& .controller-wrapper": {
          position: "relative",
          zIndex: 2,
        },
        "& .react-joystick-controller": {
          boxShadow: "none",
          opacity: 0.75,
        },
      }}
    >
      {/* 조이스틱 */}
      <Joystick
        baseRadius={scaledBaseRadius}
        controllerRadius={scaledControllerRadius}
        {...others}
      />

      {/* 조이스틱 장식 */}
      <Box
        component="svg"
        viewBox="0 0 100 100"
        sx={{
          width: "80%",
          height: "80%",
          position: "absolute",
          top: "10%",
          left: "10%",
          pointerEvents: "none",
          overflow: "visible",
          zIndex: 1,
        }}
      >
        <Box
          component="circle"
          cx="50"
          cy="50"
          r="49"
          fill="none"
          stroke={theme.palette.secondary.main}
          strokeWidth="3"
          strokeLinecap="round"
          strokeDasharray="76.97 307.88"
          transform="rotate(-135 50 50)"
          sx={{
            filter: `drop-shadow(0 -4px 8px ${theme.palette.secondary.main})`,
          }}
        />
      </Box>
    </Stack>
  );
};

export default StyledJoystick;
