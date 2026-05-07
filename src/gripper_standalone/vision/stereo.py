from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Optional, Tuple


def _require_cv2_np():
    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except Exception as exc:
        raise RuntimeError(
            "视觉功能需要安装 opencv-python 和 numpy：python -m pip install -e ."
        ) from exc
    return cv2, np


def default_calibration_path() -> Path:
    return Path(__file__).resolve().parents[1] / "config" / "calibration_parameter.json"


@dataclass
class StereoCameraInfo:
    device_id: int
    opened: bool
    width: int = 0
    height: int = 0
    fps: float = 0.0
    backend: str = ""


@dataclass
class StereoCalibration:
    left_camera_matrix: Any
    right_camera_matrix: Any
    left_distortion: Any
    right_distortion: Any
    rotation: Any
    translation: Any
    model: str = "pinhole"

    @classmethod
    def load(cls, path: str | Path | None = None) -> "StereoCalibration":
        cv2, np = _require_cv2_np()
        _ = cv2
        config_path = Path(path) if path else default_calibration_path()
        with config_path.open("r", encoding="utf-8") as f:
            config = json.load(f)
        two_config = config.get("two") or {}
        if not two_config:
            raise ValueError(f"标定文件缺少 two 双目标定参数: {config_path}")

        model = str(two_config.get("model", "pinhole")).lower()
        return cls(
            left_camera_matrix=np.array(two_config.get("left_camera_matrix", []), dtype=np.float64),
            right_camera_matrix=np.array(two_config.get("right_camera_matrix", []), dtype=np.float64),
            left_distortion=_parse_distortion(two_config.get("left_distortion", []), model),
            right_distortion=_parse_distortion(two_config.get("right_distortion", []), model),
            rotation=np.array(two_config.get("R", []), dtype=np.float64),
            translation=np.array(two_config.get("T", []), dtype=np.float64).reshape(3, 1),
            model=model,
        )

    @property
    def baseline_m(self) -> float:
        t = self.translation
        tx = float(t[0, 0])
        return abs(tx) / 1000.0 if abs(tx) > 10 else abs(tx)

    @property
    def focal_px(self) -> float:
        return float((self.left_camera_matrix[0, 0] + self.right_camera_matrix[0, 0]) / 2.0)

    def to_json_dict(self) -> dict[str, Any]:
        return {
            "two": {
                "left_camera_matrix": _tolist(self.left_camera_matrix),
                "right_camera_matrix": _tolist(self.right_camera_matrix),
                "left_distortion": [_tolist(self.left_distortion.reshape(-1))],
                "right_distortion": [_tolist(self.right_distortion.reshape(-1))],
                "R": _tolist(self.rotation),
                "T": _tolist(self.translation.reshape(-1)),
                "model": self.model,
            }
        }


def _tolist(value: Any) -> list[Any]:
    if hasattr(value, "tolist"):
        return value.tolist()
    return list(value)


def _parse_distortion(distortion: Any, model: str):
    _, np = _require_cv2_np()
    if not distortion:
        return np.zeros(4 if model == "fisheye" else 5, dtype=np.float64)
    if isinstance(distortion[0], list):
        if len(distortion[0]) > 1:
            return np.array(distortion[0], dtype=np.float64)
        return np.array([row[0] for row in distortion if row], dtype=np.float64)
    return np.array(distortion, dtype=np.float64)


def split_stereo_frame(frame: Any) -> Tuple[Any, Any]:
    """Split a side-by-side stereo camera frame into left and right images."""
    if frame is None:
        raise ValueError("空相机帧")
    height, width = frame.shape[:2]
    if width < 2:
        raise ValueError(f"无效帧宽度: {width}")
    mid = width // 2
    return frame[:, :mid].copy(), frame[:, mid:].copy()


def list_camera_devices(max_devices: int = 8) -> list[StereoCameraInfo]:
    cv2, _ = _require_cv2_np()
    devices: list[StereoCameraInfo] = []
    for device_id in range(max(0, int(max_devices))):
        cap = cv2.VideoCapture(device_id, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(device_id)
        opened = cap.isOpened()
        info = StereoCameraInfo(
            device_id=device_id,
            opened=opened,
            width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0) if opened else 0,
            height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0) if opened else 0,
            fps=float(cap.get(cv2.CAP_PROP_FPS) or 0.0) if opened else 0.0,
            backend=cap.getBackendName() if opened and hasattr(cap, "getBackendName") else "",
        )
        devices.append(info)
        cap.release()
    return devices


class StereoVision:
    """Standalone stereo camera, rectification, disparity and depth helper."""

    def __init__(
        self,
        calibration_path: str | Path | None = None,
        *,
        min_disparity: int = 0,
        num_disparities: int = 128,
        block_size: int = 5,
        uniqueness_ratio: int = 10,
    ) -> None:
        self.calibration_path = Path(calibration_path) if calibration_path else default_calibration_path()
        self.calibration = StereoCalibration.load(self.calibration_path)
        self.image_size: Optional[tuple[int, int]] = None
        self.R1 = self.R2 = self.P1 = self.P2 = self.Q = None
        self.map1_left = self.map2_left = None
        self.map1_right = self.map2_right = None
        self.stereo_matcher = None
        self.update_sgbm_params(min_disparity, num_disparities, block_size, uniqueness_ratio)

    def setup_rectification(self, image_size: tuple[int, int]) -> bool:
        cv2, np = _require_cv2_np()
        w, h = image_size
        calib = self.calibration
        translation = calib.translation.copy()
        if abs(float(translation[0, 0])) > 10:
            translation = translation / 1000.0

        if calib.model == "fisheye":
            try:
                d1 = calib.left_distortion.reshape(4, 1)
                d2 = calib.right_distortion.reshape(4, 1)
                new_k1 = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
                    calib.left_camera_matrix, d1, (w, h), np.eye(3), balance=0.0
                )
                new_k2 = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
                    calib.right_camera_matrix, d2, (w, h), np.eye(3), balance=0.0
                )
                self.R1, self.R2, self.P1, self.P2, self.Q, _, _ = cv2.stereoRectify(
                    new_k1,
                    np.zeros(5),
                    new_k2,
                    np.zeros(5),
                    (w, h),
                    calib.rotation,
                    translation,
                    flags=cv2.CALIB_ZERO_DISPARITY,
                    alpha=0.0,
                )
                self.map1_left, self.map2_left = cv2.fisheye.initUndistortRectifyMap(
                    calib.left_camera_matrix, d1, self.R1, self.P1, (w, h), cv2.CV_16SC2
                )
                self.map1_right, self.map2_right = cv2.fisheye.initUndistortRectifyMap(
                    calib.right_camera_matrix, d2, self.R2, self.P2, (w, h), cv2.CV_16SC2
                )
            except Exception:
                self._setup_pinhole_rectification((w, h), translation)
        else:
            self._setup_pinhole_rectification((w, h), translation)

        self.image_size = (w, h)
        return True

    def _setup_pinhole_rectification(self, image_size: tuple[int, int], translation: Any) -> None:
        cv2, _ = _require_cv2_np()
        calib = self.calibration
        w, h = image_size
        self.R1, self.R2, self.P1, self.P2, self.Q, _, _ = cv2.stereoRectify(
            calib.left_camera_matrix,
            calib.left_distortion,
            calib.right_camera_matrix,
            calib.right_distortion,
            (w, h),
            calib.rotation,
            translation,
            flags=cv2.CALIB_ZERO_DISPARITY,
            alpha=0.0,
        )
        self.map1_left, self.map2_left = cv2.initUndistortRectifyMap(
            calib.left_camera_matrix, calib.left_distortion, self.R1, self.P1, (w, h), cv2.CV_16SC2
        )
        self.map1_right, self.map2_right = cv2.initUndistortRectifyMap(
            calib.right_camera_matrix, calib.right_distortion, self.R2, self.P2, (w, h), cv2.CV_16SC2
        )

    def update_sgbm_params(
        self,
        min_disparity: int = 0,
        num_disparities: int = 128,
        block_size: int = 5,
        uniqueness_ratio: int = 10,
    ) -> None:
        cv2, _ = _require_cv2_np()
        num_disparities = max(16, int(num_disparities))
        num_disparities = (num_disparities // 16) * 16
        block_size = max(3, int(block_size))
        if block_size % 2 == 0:
            block_size += 1
        p1 = 8 * 3 * block_size**2
        p2 = 32 * 3 * block_size**2
        self.stereo_matcher = cv2.StereoSGBM_create(
            minDisparity=int(min_disparity),
            numDisparities=num_disparities,
            blockSize=block_size,
            P1=p1,
            P2=p2,
            disp12MaxDiff=1,
            uniquenessRatio=int(uniqueness_ratio),
            speckleWindowSize=200,
            speckleRange=32,
            preFilterCap=63,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )

    def rectify_pair(self, left_image: Any, right_image: Any) -> tuple[Any, Any]:
        cv2, _ = _require_cv2_np()
        h, w = left_image.shape[:2]
        if self.image_size != (w, h) or self.map1_left is None:
            self.setup_rectification((w, h))
        return (
            cv2.remap(left_image, self.map1_left, self.map2_left, cv2.INTER_LINEAR),
            cv2.remap(right_image, self.map1_right, self.map2_right, cv2.INTER_LINEAR),
        )

    def compute_disparity(self, left_image: Any, right_image: Any) -> Any:
        cv2, np = _require_cv2_np()
        rect_left, rect_right = self.rectify_pair(left_image, right_image)
        gray_left = cv2.cvtColor(rect_left, cv2.COLOR_BGR2GRAY) if len(rect_left.shape) == 3 else rect_left
        gray_right = cv2.cvtColor(rect_right, cv2.COLOR_BGR2GRAY) if len(rect_right.shape) == 3 else rect_right
        gray_left = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray_left)
        gray_right = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray_right)
        gray_left = cv2.GaussianBlur(gray_left, (3, 3), 0)
        gray_right = cv2.GaussianBlur(gray_right, (3, 3), 0)
        disparity = self.stereo_matcher.compute(gray_left, gray_right).astype(np.float32) / 16.0
        disparity[disparity < 0] = 0
        disparity[disparity > 256] = 0
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        disparity = cv2.morphologyEx(disparity, cv2.MORPH_CLOSE, kernel)
        return cv2.bilateralFilter(disparity.astype(np.float32), 7, 50, 50)

    def create_depth_map(self, left_image: Any, right_image: Any) -> tuple[Any, Any]:
        _, np = _require_cv2_np()
        disparity = self.compute_disparity(left_image, right_image)
        depth = np.zeros_like(disparity, dtype=np.float32)
        valid = disparity > 0
        depth[valid] = (self.calibration.focal_px * self.calibration.baseline_m) / disparity[valid]
        depth = np.clip(depth, 0.05, 2.5)
        return depth, disparity

    def estimate_depth_region(self, u: int, v: int, disparity_map: Any, region_size: int = 9) -> Optional[float]:
        _, np = _require_cv2_np()
        if disparity_map is None or disparity_map.size == 0:
            return None
        h, w = disparity_map.shape
        if not (0 <= int(u) < w and 0 <= int(v) < h):
            return None
        half = max(1, int(region_size) // 2)
        region = disparity_map[max(0, v - half) : min(h, v + half + 1), max(0, u - half) : min(w, u + half + 1)]
        valid = region[region > 0]
        if len(valid) < 3:
            return None
        mean = float(np.mean(valid))
        std = float(np.std(valid))
        filtered = valid[np.abs(valid - mean) <= 2 * std] if std > 0 else valid
        disparity = float(np.median(filtered if len(filtered) else valid))
        if disparity <= 0:
            return None
        return (self.calibration.focal_px * self.calibration.baseline_m) / disparity

    def get_3d_point(self, u: int, v: int, left_image: Any, right_image: Any) -> Optional[tuple[float, float, float]]:
        depth, disparity = self.create_depth_map(left_image, right_image)
        _ = depth
        z = self.estimate_depth_region(u, v, disparity)
        if z is None:
            return None
        k = self.calibration.left_camera_matrix
        x = (int(u) - float(k[0, 2])) * z / float(k[0, 0])
        y = (int(v) - float(k[1, 2])) * z / float(k[1, 1])
        return x, y, z

    def visualize_depth(self, depth_map: Any) -> Any:
        cv2, np = _require_cv2_np()
        valid = depth_map > 0
        if not np.any(valid):
            return np.zeros((*depth_map.shape, 3), dtype=np.uint8)
        depths = depth_map[valid]
        low = float(np.percentile(depths, 5))
        high = float(np.percentile(depths, 95))
        normalized = np.zeros_like(depth_map, dtype=np.uint8)
        if high > low:
            clipped = np.clip(depth_map, low, high)
            normalized[valid] = (255 * (clipped[valid] - low) / (high - low)).astype(np.uint8)
        colored = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
        colored[~valid] = [0, 0, 0]
        cv2.putText(colored, f"{low:.2f}m - {high:.2f}m", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        return colored


def calibrate_stereo_camera(
    left_dir: str | Path,
    right_dir: str | Path,
    *,
    board_cols: int = 10,
    board_rows: int = 7,
    square_size: float = 22.0,
    model: str = "fisheye",
    output_path: str | Path | None = None,
) -> StereoCalibration:
    cv2, np = _require_cv2_np()
    left_path = Path(left_dir)
    right_path = Path(right_dir)
    image_names = sorted(name.name for name in left_path.iterdir() if name.is_file())
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    objp = np.zeros((1, board_cols * board_rows, 3), np.float32)
    objp[0, :, :2] = np.mgrid[0:board_cols, 0:board_rows].T.reshape(-1, 2)
    objp[0, :, 0] *= float(square_size)
    objp[0, :, 1] *= float(square_size)
    objpoints = []
    imgpoints_l = []
    imgpoints_r = []
    image_size = None

    for name in image_names:
        left_img = cv2.imread(str(left_path / name))
        right_img = cv2.imread(str(right_path / name))
        if left_img is None or right_img is None:
            continue
        gray_l = cv2.cvtColor(left_img, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(right_img, cv2.COLOR_BGR2GRAY)
        ret_l, corners_l = cv2.findChessboardCorners(gray_l, (board_cols, board_rows), None)
        ret_r, corners_r = cv2.findChessboardCorners(gray_r, (board_cols, board_rows), None)
        if ret_l and ret_r:
            image_size = gray_l.shape[::-1]
            objpoints.append(objp.copy())
            imgpoints_l.append(cv2.cornerSubPix(gray_l, corners_l, (11, 11), (-1, -1), criteria))
            imgpoints_r.append(cv2.cornerSubPix(gray_r, corners_r, (11, 11), (-1, -1), criteria))

    if image_size is None or len(objpoints) < 3:
        raise RuntimeError(f"有效双目标定图太少: {len(objpoints)} 组，至少需要 3 组")

    model = model.lower()
    if model == "fisheye":
        obj = [o.reshape(-1, 1, 3).astype(np.float64) for o in objpoints]
        img_l = [p.reshape(-1, 1, 2).astype(np.float64) for p in imgpoints_l]
        img_r = [p.reshape(-1, 1, 2).astype(np.float64) for p in imgpoints_r]
        k1 = np.zeros((3, 3))
        d1 = np.zeros((4, 1))
        k2 = np.zeros((3, 3))
        d2 = np.zeros((4, 1))
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW
        _, k1, d1, _, _ = cv2.fisheye.calibrate(obj, img_l, image_size, k1, d1, None, None, flags=flags, criteria=criteria)
        _, k2, d2, _, _ = cv2.fisheye.calibrate(obj, img_r, image_size, k2, d2, None, None, flags=flags, criteria=criteria)
        result = cv2.fisheye.stereoCalibrate(
            obj, img_l, img_r, k1, d1, k2, d2, image_size, np.eye(3), np.zeros((3, 1)), flags=cv2.fisheye.CALIB_FIX_INTRINSIC, criteria=criteria
        )
        _, k1, d1, k2, d2, r, t, _, _ = result
    else:
        _, k1, d1, _, _ = cv2.calibrateCamera(objpoints, imgpoints_l, image_size, None, None)
        _, k2, d2, _, _ = cv2.calibrateCamera(objpoints, imgpoints_r, image_size, None, None)
        _, k1, d1, k2, d2, r, t, _, _ = cv2.stereoCalibrate(objpoints, imgpoints_l, imgpoints_r, k1, d1, k2, d2, image_size)

    calibration = StereoCalibration(k1, k2, d1, d2, r, t, model=model)
    if output_path:
        save_calibration(calibration, output_path)
    return calibration


def save_calibration(calibration: StereoCalibration, output_path: str | Path) -> None:
    path = Path(output_path)
    existing: dict[str, Any] = {}
    if path.exists():
        with path.open("r", encoding="utf-8") as f:
            existing = json.load(f)
    existing.update(calibration.to_json_dict())
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        json.dump(existing, f, ensure_ascii=False, indent=2)
