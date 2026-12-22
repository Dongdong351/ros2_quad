import { createHashRouter, Navigate } from "react-router-dom";
import { Control, Main, Slam } from "../pages";
import RootLayout from "./RootLayout";

// 정적 파일(python3 -m http.server)로 서빙 → 새로고침해도 404가 안 나게 해시 라우터
export const router = createHashRouter(
  [
    {
      path: "/",
      element: <RootLayout />,
      children: [
        {
          index: true,
          element: <Main />,
        },
        {
          path: "control",
          element: <Control />,
        },
        {
          path: "slam",
          element: <Slam />,
        },
        {
          path: "*",
          element: <Navigate to="/" />,
        },
      ],
    },
  ],
  {
    basename: "/",
  },
);
