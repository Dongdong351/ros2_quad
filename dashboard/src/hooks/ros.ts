import { useAtomValue, useSetAtom } from "jotai";
import { enqueueSnackbar } from "notistack";
import { useCallback, useEffect } from "react";
import { MODE_NAMES, QuadRos } from "../services/ros";
import {
  batteryAtom,
  ipAtom,
  isConnectedAtom,
  quadStateAtom,
  rosbridgePortAtom,
} from "../states";

// 앱 전체에서 rosbridge 연결은 하나
const quadRos = new QuadRos();

export const useQuadRos = () => {
  const ip = useAtomValue(ipAtom);
  const port = useAtomValue(rosbridgePortAtom);
  const setIsConnected = useSetAtom(isConnectedAtom);
  const setQuadState = useSetAtom(quadStateAtom);
  const setBattery = useSetAtom(batteryAtom);

  useEffect(() => {
    quadRos.onState = setQuadState;
    quadRos.onBattery = setBattery;
    quadRos.onClose = () => {
      setIsConnected(false);
      setQuadState(null);
      setBattery(null);
    };
    quadRos.onModeRejected = (mode, message) => {
      enqueueSnackbar(`${MODE_NAMES[mode]} 요청 거부: ${message}`, {
        variant: "warning",
      });
    };
  }, [setIsConnected, setQuadState, setBattery]);

  const connect = useCallback(async () => {
    const host = ip.trim();
    const normalizedPort = port.trim();
    if (!host || !normalizedPort) {
      throw new Error("IP와 rosbridge Port를 입력해 주세요.");
    }
    await quadRos.connect(`ws://${host}:${normalizedPort}`);
    setIsConnected(true);
  }, [ip, port, setIsConnected]);

  return {
    connect,
    setMode: quadRos.setMode,
    setCommand: quadRos.setCommand,
    stop: quadRos.stop,
    cancelNavGoal: quadRos.cancelNavGoal,
    subscribe: quadRos.subscribe,
    unsubscribe: quadRos.unsubscribe,
  };
};
