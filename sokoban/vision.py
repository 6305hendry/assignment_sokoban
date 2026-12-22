"""Live GVS + cap detection adapter for the integrated system.

The camera, marker geometry, calibration and filtering are reused from the
Ostfalia GVS modules; cylinder detection is reused from cylinder_det and extended
with configurable HSV ranges and click-to-sample color selection.
"""

# This logic/func is from ostfalia_sokoban_global_vison; modified by the Sokoban
# integration to combine GVS robot tracking with board-node cap detections.
import json
import math
import os
import time
from datetime import datetime

import cv2
import numpy as np
import yaml

import cylinder_detector
from gvs.sokoban import config as gvs_config
from gvs.sokoban.camera import Camera
from gvs.sokoban.vision import Calibration, CornerAccumulator, MarkerDetector, load_intrinsics
from gvs.sokoban.world import World


def load_config(path=None):
    config_path = path or os.path.join(os.path.dirname(__file__), "config.yaml")
    with open(config_path, "r", encoding="utf-8") as file:
        return yaml.safe_load(file)


def calibration_prefix(path):
    for suffix in ("_gvs.json", "_board.json"):
        if path.endswith(suffix):
            return path[:-len(suffix)]
    return path


def profile_ranges(cfg):
    name = cfg["vision"]["color_profile"]
    profiles = cfg["vision"]["color_profiles"]
    if name not in profiles:
        raise ValueError(f"Unknown cap color profile {name!r}; choose from {', '.join(profiles)}")
    return profiles[name]["ranges"]


def _sample_color(frame, point):
    x, y = point
    if x < 0 or y < 0 or y >= frame.shape[0] or x >= frame.shape[1]:
        return None, "Click was outside the camera image."
    bgr = np.uint8([[frame[y, x]]])
    h, s, v = map(int, cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[0, 0])
    if s < 45 or v < 45:
        return None, "That sample looks white/gray/black; click the colored cap surface, not the board."
    width = 10
    sat_low, val_low = max(40, s - 90), max(35, v - 90)
    if h < width:
        return [[[0, sat_low, val_low], [min(180, h + width), 255, 255]],
                [[max(0, 180 - (width - h)), sat_low, val_low], [180, 255, 255]]], None
    if h > 180 - width:
        return [[[max(0, h - width), sat_low, val_low], [180, 255, 255]],
                [[0, sat_low, val_low], [min(180, h + width - 180), 255, 255]]], None
    return [[[max(0, h - width), sat_low, val_low],
             [min(180, h + width), 255, 255]]], None


class VisionSystem:
    """Reads one calibrated camera and exposes the current robot/cap board state."""

    def __init__(self, cfg, prefix):
        self.cfg = cfg
        robot_ids = [cfg["markers"]["petoi"]] + list(cfg["markers"]["pocketbots"])
        expected_count = cfg["pocketbot"]["count"]
        if not 1 <= expected_count <= 15:
            raise ValueError("pocketbot.count must be between 1 and 15.")
        if len(cfg["markers"]["pocketbots"]) != expected_count:
            raise ValueError("markers.pocketbots must contain one marker ID per configured Pocketbot.")
        if len(set(robot_ids + list(range(4)))) != len(robot_ids) + 4:
            raise ValueError("Petoi, Pocketbot, and arena-corner marker IDs must be unique.")
        self.prefix = calibration_prefix(prefix)
        self.gvs_cfg = gvs_config.load(os.path.join(os.path.dirname(__file__), cfg["vision"]["gvs_config"]))
        self.gvs_cfg.camera.index = cfg["vision"]["camera_index"]
        self.gvs_calibration = Calibration.load(self.prefix + "_gvs.json")
        with open(self.prefix + "_board.json", "r", encoding="utf-8") as file:
            self.board_calibration = json.load(file)
        self.camera = Camera(self.gvs_cfg.camera)
        self.marker_detector = MarkerDetector(self.gvs_cfg.markers.dictionary)
        self.world = World(self.gvs_cfg)
        if cfg["vision"].get("_force_color_profile"):
            self.color_ranges = profile_ranges(cfg)
        else:
            self.color_ranges = self.board_calibration.get("cap_color_ranges") or profile_ranges(cfg)
        self.latest_frame = None
        self.latest_caps = []
        self.latest_stamp = 0.0

    def close(self):
        self.camera.close()

    def observe(self):
        frame, stamp = self.camera.read()
        if frame is None:
            raise RuntimeError("Camera stopped returning frames.")
        if tuple(frame.shape[1::-1]) != tuple(self.gvs_calibration.image_size):
            raise RuntimeError("Camera resolution differs from calibration; recalibrate this camera.")
        detections = self.marker_detector.detect(frame)
        observations = {}
        marker_heights = {
            self.cfg["markers"]["petoi"]: self.gvs_cfg.markers.petoi.height,
            **{mid: self.gvs_cfg.markers.pocketbot.height for mid in self.cfg["markers"]["pocketbots"]},
        }
        for detection in detections:
            if detection.id not in marker_heights:
                continue
            x, y, theta = self.gvs_calibration.marker_pose(detection, marker_heights[detection.id])
            observations[detection.id] = (x, y, theta, detection.size_px)
        now = time.monotonic()
        self.world.update(observations, now)
        self.latest_caps, _, _ = cylinder_detector.process(
            frame, self.board_calibration, [90, 60, 60], [130, 255, 255], self.color_ranges
        )
        self.latest_frame, self.latest_stamp = frame, stamp
        return self.state()

    def state(self):
        return {
            "robots": [self.robot_pose(mid) for mid in self.cfg["markers"]["pocketbots"]],
            "petoi": self.robot_pose(self.cfg["markers"]["petoi"]),
            "caps": [int(cap["row"]) * self.cfg["field"]["columns"] + int(cap["col"])
                     for cap in self.latest_caps if cap["on_node"]],
            "off_node_caps": [cap for cap in self.latest_caps if not cap["on_node"]],
            "seen_at": self.latest_stamp,
        }

    def robot_pose(self, marker_id):
        pose = self.world.get(marker_id, max_age=self.cfg["vision"]["marker_max_age_s"])
        if pose is None:
            return None
        return {"x": pose.x, "y": pose.y, "theta": pose.theta, "vx": pose.vx, "vy": pose.vy,
                "seen": pose.seen, "age": pose.age}

    def board_state(self):
        rows = len(self.board_calibration["rows"])
        columns = len(self.board_calibration["cols"])
        if (rows, columns) != (self.cfg["field"]["rows"], self.cfg["field"]["columns"]):
            raise ValueError(
                f"Board calibration detected {columns} columns x {rows} rows; "
                f"planner requires {self.cfg['field']['columns']} x {self.cfg['field']['rows']} nodes."
            )
        state = self.state()
        robots = []
        for pose in state["robots"]:
            if pose is None or not pose["seen"]:
                raise ValueError("All configured Pocketbot markers must be visible to read the initial state.")
            node = self.xy_to_node(pose["x"], pose["y"])
            heading = int(round((math.pi / 2 - pose["theta"]) / (math.pi / 2))) % 4
            robots.append((node, heading))
        if state["off_node_caps"]:
            raise ValueError("One or more caps are not centred on a grid node.")
        return {"caps": state["caps"], "robots": robots}

    def xy_to_node(self, x, y):
        columns, rows = self.cfg["field"]["columns"], self.cfg["field"]["rows"]
        xmin, ymin, xmax, ymax = self.cfg["field"]["bounds_mm"]
        col = int(round((x - xmin) * (columns - 1) / (xmax - xmin)))
        row = int(round((y - ymin) * (rows - 1) / (ymax - ymin)))
        if not (0 <= col < columns and 0 <= row < rows):
            raise ValueError(f"Robot is outside the configured field: ({x:.1f}, {y:.1f}) mm.")
        node_x = xmin + col * (xmax - xmin) / (columns - 1)
        node_y = ymin + row * (ymax - ymin) / (rows - 1)
        tolerance = self.cfg["field"]["node_tolerance_mm"]
        if math.hypot(x - node_x, y - node_y) > tolerance:
            raise ValueError(f"Pocketbot at ({x:.1f}, {y:.1f}) mm is not on a grid node.")
        return row * columns + col

    def node_to_xy(self, node):
        columns, rows = self.cfg["field"]["columns"], self.cfg["field"]["rows"]
        xmin, ymin, xmax, ymax = self.cfg["field"]["bounds_mm"]
        col, row = node % columns, node // columns
        return (xmin + col * (xmax - xmin) / (columns - 1),
                ymin + row * (ymax - ymin) / (rows - 1))

    def show(self, window="Sokoban GVS"):
        if self.latest_frame is None:
            return
        frame = self.latest_frame.copy()
        state = self.state()
        lines = []
        for i, pose in enumerate(state["robots"], 1):
            lines.append(f"PBot {i}: unseen" if pose is None else
                         f"PBot {i}: ({pose['x']:.0f},{pose['y']:.0f}) mm")
        pose = state["petoi"]
        lines.append("Petoi: unseen" if pose is None else f"Petoi: ({pose['x']:.0f},{pose['y']:.0f}) mm")
        lines.append(f"Caps: {state['caps']}; off-node: {len(state['off_node_caps'])}")
        for index, line in enumerate(lines):
            cv2.putText(frame, line, (12, 28 + index * 25), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(frame, line, (12, 28 + index * 25), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(window, frame)
        return cv2.waitKey(1) & 0xFF


def calibrate_live(cfg):
    """Collect GVS corners and board grid from live frames; save timestamped calibration pair."""
    gvs_cfg = gvs_config.load(os.path.join(os.path.dirname(__file__), cfg["vision"]["gvs_config"]))
    gvs_cfg.camera.index = cfg["vision"]["camera_index"]
    camera = Camera(gvs_cfg.camera)
    detector = MarkerDetector(gvs_cfg.markers.dictionary)
    accumulator = CornerAccumulator(gvs_cfg.markers.corners, 30)
    board_calibration = None
    last_board_error = None
    clicked = {"point": None}
    selected_ranges = None

    def on_click(*callback_args):
        event, x, y = callback_args[:3]
        if event == cv2.EVENT_LBUTTONDOWN:
            clicked["point"] = (x, y)

    window = "Sokoban live calibration - click a colored cap, Q to cancel"
    K = dist = None
    window_created = False
    try:
        cv2.namedWindow(window)
        window_created = True
        cv2.setMouseCallback(window, on_click)
        while True:
            frame, _ = camera.read()
            if frame is None:
                raise RuntimeError("Camera stopped returning frames during calibration.")
            dets = detector.detect(frame)
            accumulator.add(dets)
            if K is None:
                height, width = frame.shape[:2]
                K, dist, source = load_intrinsics(
                    gvs_config.path(gvs_cfg.camera.intrinsics_file), width, height, gvs_cfg.camera.hfov_deg
                )
                print(f"[vision] camera intrinsics: {source}")
            if board_calibration is None:
                try:
                    board_calibration = cylinder_detector.calibrate(frame)
                    print("[vision] board grid calibrated; leave caps on the board for color sampling.")
                except RuntimeError as error:
                    if str(error) != last_board_error:
                        print(f"[vision] waiting for board calibration: {error}")
                        last_board_error = str(error)
            clicked_at = clicked["point"]
            if clicked_at is not None:
                ranges, error = _sample_color(frame, clicked_at)
                if error:
                    print(f"[vision] {error}")
                else:
                    selected_ranges = ranges
                    print(f"[vision] sampled HSV ranges from {clicked_at}: {ranges}")
                clicked["point"] = None
            status = "Show all 4 corner tags; empty grid required for grid calibration."
            if accumulator.ready():
                status = "Corners ready. Click a cap to sample color, or Enter to use configured color."
            for index, line in enumerate((status, f"corners: {accumulator.progress()}")):
                cv2.putText(frame, line, (12, 28 + index * 28), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(frame, line, (12, 28 + index * 28), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(window, frame)
            key = cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):
                raise RuntimeError("Calibration cancelled.")
            if accumulator.ready() and board_calibration is not None and (
                    selected_ranges is not None or key in (10, 13)):
                height, width = frame.shape[:2]
                gvs_cal = Calibration.from_corners(
                    accumulator.centres(), gvs_cfg.markers.corners, K, dist, (width, height)
                )
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                directory = os.path.join(os.path.dirname(__file__), cfg["vision"]["calibration_dir"])
                os.makedirs(directory, exist_ok=True)
                prefix = os.path.join(directory, stamp)
                board_calibration["cap_color_ranges"] = selected_ranges or profile_ranges(cfg)
                with open(prefix + "_board.json", "w", encoding="utf-8") as file:
                    json.dump(board_calibration, file, indent=2)
                gvs_cal.save(prefix + "_gvs.json")
                print(f"[vision] saved calibration pair {prefix}_gvs.json and {prefix}_board.json")
                return prefix
    finally:
        camera.close()
        if window_created:
            cv2.destroyWindow(window)


def view_live(cfg, prefix):
    system = VisionSystem(cfg, prefix)
    try:
        print(f"[vision] loaded calibration {system.prefix}")
        while True:
            system.observe()
            if system.show() in (ord("q"), 27):
                break
    finally:
        system.close()
        cv2.destroyAllWindows()
