import cv2
import numpy as np

from quad_camera.camera_relay_node import quantize_depth_mm


def test_quantize_depth_mm_reduces_png_and_decodes_within_8mm():
    rng = np.random.default_rng(42)
    h, w = 480, 640
    # Simulate a person standing at ~1.8 m + noisy room background + far noise > 7 m
    base = np.full((h, w), 3500, dtype=np.uint16)
    base[80:420, 220:400] = 1800
    base[:60, :] = 8500  # Far ceiling/window IR noise beyond depth_max_mm
    noisy = np.clip(base.astype(np.int32) + rng.integers(-6, 7, size=(h, w)), 0, 12000).astype(np.uint16)

    quant = quantize_depth_mm(noisy, quant_mask=0xFFF8, max_depth_mm=7000)
    assert quant.dtype == np.uint16
    assert np.all(quant[:60, :] == 0)
    assert np.max(np.abs(quant[80:420, 220:400].astype(np.int32) - noisy[80:420, 220:400].astype(np.int32))) <= 7

    ok_raw, png_raw = cv2.imencode('.png', noisy, [int(cv2.IMWRITE_PNG_COMPRESSION), 1])
    ok_q, png_q = cv2.imencode('.png', quant, [int(cv2.IMWRITE_PNG_COMPRESSION), 2])
    assert ok_raw and ok_q
    assert len(png_q) < len(png_raw) * 0.60

    # The original test decoded with yuil_dog_perception.tracker_core, which is not in this repo: plain PNG decode here.
    decoded = cv2.imdecode(png_q, cv2.IMREAD_UNCHANGED)
    assert decoded is not None and np.array_equal(decoded, quant)
