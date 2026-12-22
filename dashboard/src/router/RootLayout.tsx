import { useAtomValue } from "jotai";
import { Outlet, useNavigate } from "react-router-dom";
import { isConnectedAtom } from "../states";
import { useEffect } from "react";
import { useQuadRos } from "../hooks/ros";

export type RootLayoutContext = {
  ros: ReturnType<typeof useQuadRos>;
};

const RootLayout = () => {
  const navigate = useNavigate();

  const isConnected = useAtomValue(isConnectedAtom);
  const ros = useQuadRos();

  useEffect(() => {
    if (isConnected) {
      navigate("/control");
    } else {
      navigate("/");
    }
  }, [isConnected, navigate]);

  return (
    <>
      <Outlet context={{ ros } satisfies RootLayoutContext} />
    </>
  );
};

export default RootLayout;
