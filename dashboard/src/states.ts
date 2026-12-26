import { atom } from "jotai";
import { atomWithStorage } from "jotai/utils";

import type { Block } from "./pages/Control/MotionPlannerDrawer";
import type { Battery, QuadState } from "./services/ros";

// 대시보드를 연 주소(Jetson)가 있으면 그것, 아니면 저장된 값
const pageHost = window.location.hostname;
export const ipAtom =
  pageHost && pageHost !== "localhost" && pageHost !== "127.0.0.1"
    ? atom(pageHost)
    : atomWithStorage("ip", "192.168.0.1");
export const rosbridgePortAtom = atomWithStorage("rosbridgePort", "9090");
export const isConnectedAtom = atom(false);
export const motionBlocksAtom = atomWithStorage<Block[]>("motionBlocks", []);

/** `/quad_state` 최신값. 연결 전이나 끊기면 null */
export const quadStateAtom = atom<QuadState | null>(null);

/** `/battery_state` 최신값과 받은 시각. 받은 적이 없거나 끊기면 null */
export const batteryAtom = atom<Battery | null>(null);
