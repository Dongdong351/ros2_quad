import { createTheme, responsiveFontSizes } from "@mui/material";
import { PaletteMode } from "@mui/material/styles";

// 색상 팔레트
const getPalette = (mode: PaletteMode) => {
  return {
    primary: {
      main: "#0071BC",
      dark: "#005B96",
      light: "#007AFF",
    },
    secondary: {
      main: mode === "light" ? "#ECEEF1" : "#2C2E33",
    },
    text: {
      primary: mode === "light" ? "#424E5E" : "#E4E6E9",
      secondary: mode === "light" ? "#677383" : "#A8B1BC",
    },
    success: {
      main: "#1D9E75",
      light: "#eaf5ea",
    },
    info: {
      main: "#0071bc",
      light: "#ecf4fa",
    },
    warning: {
      main: "#ed6c02",
      light: "#fff3e6",
    },
    error: {
      main: "#d32f2f",
      light: "#fdecec",
    },
  };
};

// 타이포그래피
const typography = {
  fontFamily: ["Noto Sans KR", "sans-serif"].join(","),
  h1: { fontWeight: 700 },
  h2: { fontWeight: 700 },
  h3: { fontWeight: 700 },
  h4: { fontWeight: 700 },
  h5: { fontWeight: 700 },
  h6: { fontWeight: 700 },
};

// 모양
const shape = {
  borderRadius: 4,
};

// 컴포넌트
const components = {
  MuiDivider: {
    styleOverrides: {
      root: {
        borderRadius: "50px",
      },
    },
  },
  MuiTooltip: {
    defaultProps: {
      arrow: true,
      enterTouchDelay: 0,
      leaveTouchDelay: 3000,
      disableFocusListener: true,
    },
    styleOverrides: {
      tooltip: {
        fontSize: "0.9rem",
        wordBreak: "keep-all" as const,
        textWrap: "pretty",
      },
    },
  },
  MuiTypography: {
    styleOverrides: {
      root: {
        wordBreak: "keep-all" as const,
        textTransform: "none",
        userSelect: "none" as const,
      },
    },
  },
  MuiPaper: {
    styleOverrides: {
      root: {
        backgroundImage: "none",
        transition: "background-color 0.3s ease",
      },
    },
  },
  MuiIconButton: {
    defaultProps: {
      size: "small" as const,
    },
  },
  MuiAvatar: {
    defaultProps: {
      slotProps: {
        img: {
          draggable: false,
        },
      },
    },
  },
  MuiSkeleton: {
    defaultProps: {
      animation: "wave" as const,
    },
  },
  MuiSvgIcon: {
    defaultProps: {
      fontSize: "large" as const,
    },
  },
  MuiButton: {
    defaultProps: {
      disableElevation: true,
    },
  },
};

// 라이트 테마 생성
const createLightTheme = () =>
  responsiveFontSizes(
    createTheme({
      palette: {
        mode: "light",
        ...getPalette("light"),
      },
      typography,
      shape,
      components,
    }),
  );

// 다크 테마 생성
const createDarkTheme = () =>
  responsiveFontSizes(
    createTheme({
      palette: {
        mode: "dark",
        ...getPalette("dark"),
      },
      typography,
      shape,
      components,
    }),
  );

/**
 * MUI 테마 객체
 */
export const theme = createTheme({
  colorSchemes: {
    light: createLightTheme(),
    dark: createDarkTheme(),
  },
});
