import { CssBaseline, ThemeProvider } from "@mui/material";
import { theme } from "./utils/theme";
import StyledSnackbarProvider from "./components/StyledSnackbarProvider";
import { RouterProvider } from "react-router-dom";
import { router } from "./router";

const App = () => {
  return (
    <>
      <CssBaseline />
      <ThemeProvider theme={theme}>
        <StyledSnackbarProvider>
          <RouterProvider router={router} />
        </StyledSnackbarProvider>
      </ThemeProvider>
    </>
  );
};

export default App;
