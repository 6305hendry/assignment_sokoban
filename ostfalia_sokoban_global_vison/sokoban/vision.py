"""Marker detection and image -> arena (mm) mapping.

Calibration (Baltes' Doraemon idea: correct for camera geometry instead of assuming a
perfectly overhead camera):
  * A homography H maps undistorted image points to the floor plane z = 0.
    It needs only the four corner markers, no camera intrinsics.
  * solvePnP on the same four markers gives the camera centre C in the arena frame.
  * A marker at height h is on the camera ray through its floor hit P0, so
        P = C + (P0 - C) * (Cz - h) / Cz
    This removes the parallax error of a plain homography (about 3 cm for a 10 cm tall
    cylinder seen 30 degrees off centre).
"""
import json
import math
import os
from dataclasses import dataclass

import cv2
import numpy as np


# ------------------------------------------------------------------ detection
@dataclass
class Detection:
    id: int
    corners: np.ndarray  # 4x2 image px, order TL, TR, BR, BL of the printed marker

    @property
    def centre(self):
        return self.corners.mean(axis=0)

    @property
    def size_px(self):
        c = self.corners
        return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))


class MarkerDetector:
    def __init__(self, dictionary="DICT_4X4_50"):
        self.dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.adaptiveThreshWinSizeMax = 53
        self.params = p
        self.detector = cv2.aruco.ArucoDetector(self.dict, p) if hasattr(cv2.aruco, "ArucoDetector") else None

    def detect(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:  # OpenCV < 4.7
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        out = []
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                out.append(Detection(int(i), c.reshape(4, 2).astype(np.float64)))
        return out


# ------------------------------------------------------------------ intrinsics
def default_intrinsics(width, height, hfov_deg):
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1]], dtype=np.float64)
    return K, np.zeros(5)


def load_intrinsics(file, width, height, hfov_deg):
    """Returns K, dist, source. Scales K if the file was made at another resolution."""
    if file and os.path.exists(file):
        with open(file) as f:
            d = json.load(f)
        K = np.array(d["K"], dtype=np.float64)
        dist = np.array(d["dist"], dtype=np.float64).flatten()
        w0, h0 = d.get("width", width), d.get("height", height)
        if (w0, h0) != (width, height):
            K[0] *= width / w0
            K[1] *= height / h0
        return K, dist, "file"
    K, dist = default_intrinsics(width, height, hfov_deg)
    return K, dist, f"estimated from hfov={hfov_deg}"


# ------------------------------------------------------------------ calibration
class Calibration:
    def __init__(self, H, cam_pos, K, dist, image_size, corner_px=None, rms_mm=None):
        self.H = np.asarray(H, dtype=np.float64)
        self.Hinv = np.linalg.inv(self.H)
        self.C = np.asarray(cam_pos, dtype=np.float64)
        self.K = np.asarray(K, dtype=np.float64)
        self.dist = np.asarray(dist, dtype=np.float64)
        self.image_size = tuple(image_size)
        self.corner_px = corner_px or {}
        self.rms_mm = rms_mm
        self.has_dist = bool(np.any(np.abs(self.dist) > 1e-12))
        # If the corner layout is mirrored (corner 3 on the "wrong" side), z = x cross y points
        # down and the camera ends up at negative z. Heights then need the opposite sign, and
        # a left turn of the robot is a clockwise turn in arena coordinates.
        self.zsign = 1.0 if self.C[2] >= 0 else -1.0
        self.mirrored = self.C[2] < 0

    # ---------- construction
    @staticmethod
    def from_corners(corner_px, corner_mm, K, dist, image_size):
        """corner_px: {id: (u, v)} image centres, corner_mm: {id: (x, y)}."""
        ids = sorted(set(corner_px) & set(corner_mm))
        if len(ids) < 4:
            raise ValueError(f"need 4 corner markers, see {ids}")
        img = np.array([corner_px[i] for i in ids], dtype=np.float64)
        obj = np.array([corner_mm[i] for i in ids], dtype=np.float64)
        und = cv2.undistortPoints(img.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2)
        H, _ = cv2.findHomography(und, obj, 0)
        obj3 = np.hstack([obj, np.zeros((len(ids), 1))])
        ok, rvec, tvec = cv2.solvePnP(obj3, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            ok, rvec, tvec = cv2.solvePnP(obj3, img, K, dist)
        R, _ = cv2.Rodrigues(rvec)
        C = (-R.T @ tvec).flatten()
        cal = Calibration(H, C, K, dist, image_size, {int(k): list(map(float, v)) for k, v in corner_px.items()})
        back = cal.to_plane(img, 0.0)
        cal.rms_mm = float(np.sqrt(np.mean(np.sum((back - obj) ** 2, axis=1))))
        return cal

    def save(self, file):
        os.makedirs(os.path.dirname(file) or ".", exist_ok=True)
        with open(file, "w") as f:
            json.dump({"H": self.H.tolist(), "camera_position_mm": self.C.tolist(), "K": self.K.tolist(),
                       "dist": self.dist.tolist(), "image_size": list(self.image_size),
                       "corner_px": {str(k): v for k, v in self.corner_px.items()},
                       "rms_mm": self.rms_mm}, f, indent=2)

    @staticmethod
    def load(file):
        with open(file) as f:
            d = json.load(f)
        return Calibration(d["H"], d["camera_position_mm"], d["K"], d["dist"], d["image_size"],
                           {int(k): v for k, v in d.get("corner_px", {}).items()}, d.get("rms_mm"))

    # ---------- mapping
    def _undistort(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if not self.has_dist:
            return pts
        return cv2.undistortPoints(pts.reshape(-1, 1, 2), self.K, self.dist, P=self.K).reshape(-1, 2)

    def to_floor(self, pts):
        u = self._undistort(pts)
        p = np.hstack([u, np.ones((len(u), 1))]) @ self.H.T
        return p[:, :2] / p[:, 2:3]

    def to_plane(self, pts, h):
        """Image px -> arena mm for points that sit at height h (mm) above the floor."""
        p0 = self.to_floor(pts)
        hs = h * self.zsign
        s = (self.C[2] - hs) / self.C[2]
        return self.C[:2] + (p0 - self.C[:2]) * s

    def to_image(self, xy, h=0.0):
        """Arena mm (points at height h) -> image px (distorted, i.e. as in the raw frame)."""
        xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
        hs = h * self.zsign
        p0 = self.C[:2] + (xy - self.C[:2]) * self.C[2] / (self.C[2] - hs)
        p = np.hstack([p0, np.ones((len(p0), 1))]) @ self.Hinv.T
        uv = p[:, :2] / p[:, 2:3]
        if self.has_dist:  # re-apply lens distortion so overlays line up with the raw image
            K = self.K
            n = np.hstack([(uv - K[:2, 2]) / [K[0, 0], K[1, 1]], np.ones((len(uv), 1))])
            uv, _ = cv2.projectPoints(n, np.zeros(3), np.zeros(3), K, self.dist)
            uv = uv.reshape(-1, 2)
        return uv

    def camera_distance(self, xy, h):
        return float(np.linalg.norm(self.C - np.array([xy[0], xy[1], h * self.zsign])))

    def marker_pose(self, det, h, heading_offset_deg=0.0):
        """Detection -> (x, y, theta) in mm / rad. Heading = marker 'up' (the arrow on the print)."""
        c = self.to_plane(det.corners, h)
        centre = c.mean(axis=0)
        top = (c[0] + c[1]) / 2.0
        th = math.atan2(top[1] - centre[1], top[0] - centre[0]) + math.radians(heading_offset_deg)
        return float(centre[0]), float(centre[1]), wrap(th)

    def camera_moved(self, dets, corner_ids, tol_px=8.0):
        """True if a visible corner marker is far from where it was at calibration time."""
        for d in dets:
            if d.id in corner_ids and d.id in self.corner_px:
                if np.linalg.norm(d.centre - np.array(self.corner_px[d.id])) > tol_px:
                    return True
        return False


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class CornerAccumulator:
    """Averages corner marker centres over several frames for a stable calibration."""

    def __init__(self, corner_ids, frames_needed=15):
        self.ids = set(corner_ids)
        self.n = frames_needed
        self.samples = {i: [] for i in self.ids}

    def add(self, dets):
        for d in dets:
            if d.id in self.ids:
                self.samples[d.id].append(d.centre)

    def ready(self):
        return all(len(v) >= self.n for v in self.samples.values())

    def progress(self):
        return {i: len(v) for i, v in self.samples.items()}

    def centres(self):
        return {i: tuple(np.median(np.array(v[-self.n:]), axis=0)) for i, v in self.samples.items() if v}
