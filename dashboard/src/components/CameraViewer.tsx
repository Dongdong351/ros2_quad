import { CircularProgress, Stack, Typography } from "@mui/material";
import { useEffect, useState } from "react";
import { useOutletContext } from "react-router-dom";
import type { RootLayoutContext } from "../router/RootLayout";

import { WarningAmberRounded as WarningAmberRoundedIcon } from "@mui/icons-material";

// RealSense 노드(/camera, realsense2_camera)의 압축 영상. 같은 rosbridge 연결로 받는다
const CAMERA_TOPIC = "/camera/color/image_raw/compressed";
const CAMERA_TYPE = "sensor_msgs/msg/CompressedImage";
const NO_FRAME_TIMEOUT_MS = 3000;

type CompressedImage = { format: string; data: string }; // rosbridge JSON은 uint8[]을 base64 문자열로 보낸다

const CameraViewer = () => {
  const {
    ros: { subscribe, unsubscribe },
  } = useOutletContext<RootLayoutContext>();
  const [src, setSrc] = useState<string | null>(null);
  const [isStale, setIsStale] = useState(false);

  useEffect(() => {
    let timer = window.setTimeout(() => setIsStale(true), NO_FRAME_TIMEOUT_MS);
    subscribe<CompressedImage>(CAMERA_TOPIC, CAMERA_TYPE, (msg) => {
      const mime = msg.format.includes("png") ? "image/png" : "image/jpeg";
      setSrc(`data:${mime};base64,${msg.data}`);
      setIsStale(false);
      window.clearTimeout(timer);
      timer = window.setTimeout(() => setIsStale(true), NO_FRAME_TIMEOUT_MS);
    });
    return () => {
      window.clearTimeout(timer);
      unsubscribe(CAMERA_TOPIC);
    };
  }, [subscribe, unsubscribe]);

  return (
    <Stack
      sx={{
        justifyContent: "center",
        alignItems: "center",
        width: "100%",
      }}
    >
      {src && !isStale && (
        <img
          src={src}
          alt="카메라"
          style={{
            display: "block",
            width: "100%",
            aspectRatio: "16 / 9",
            objectFit: "contain",
            background: "#000",
          }}
        />
      )}
      {isStale ? (
        <Stack sx={{ alignItems: "center", color: "white" }}>
          <WarningAmberRoundedIcon sx={{ fontSize: "6rem" }} />
          <Typography variant="subtitle1">
            카메라 영상 없음 — /camera 노드(RealSense) 확인
          </Typography>
        </Stack>
      ) : (
        !src && <CircularProgress size={60} />
      )}
    </Stack>
  );
};

export default CameraViewer;
