"""Main loop: see -> model -> plan -> act, 10 times per second (Baltes' global vision loop).

Modes
  run        live camera + real Petoi, full task (default)
  view       live camera + vision + map only, no robot (detection tests, E1, Pocketbot evidence)
  calibrate  find the four corner markers, save calibration, then show live positions for a tape check
  teleop     drive the Petoi by keyboard and read distances, to measure stand-off values
  --sim      any of the above with simulated camera + Petoi
  --replay   run vision + map on a recorded raw.mp4
"""
import math
import os
import sys
import time

import cv2

from . import config as C
from .camera import Camera, VideoFileCamera
from .clock import RealClock, SimClock
from .link import Link
from .logger import RunLogger
from .petoi import NullPetoi, PetoiSerial
from .planner import Grid
from .task import Task
from .vision import Calibration, CornerAccumulator, MarkerDetector, load_intrinsics
from .viz import Viz
from .world import World

WIN = "Ostfalia Sokoban (Petoi + vision)"


class App:
    def __init__(self, cfg, args):
        self.cfg, self.args = cfg, args
        self.sim = args.sim
        self.mode = args.mode
        self.headless = args.headless
        self.names = C.id_names(cfg)
        self.corner_ids = set(cfg.markers.corners)
        rate = cfg.control.rate_hz
        if self.sim:
            speed = 0 if (self.headless and args.fast) else cfg.sim.speed
            self.clock = SimClock(rate, speed)
        elif args.replay:
            self.clock = SimClock(rate, 0 if self.headless else 1.0)
        else:
            self.clock = RealClock(rate)
        tag = ("sim_" if self.sim else "") + ("replay" if args.replay else self.mode)
        self.log = RunLogger(cfg, tag, enabled=not args.no_log and self.mode != "check")
        self.detector = MarkerDetector(cfg.markers.dictionary)
        self.world = World(cfg)
        self.robot = None
        self.calib = None
        self.frames = 0
        self.seen_count = {}
        self.warn = None

    # ---------------------------------------------------------------- setup
    def _open_devices(self):
        cfg, a = self.cfg, self.args
        if self.sim:
            from .sim import SimCamera, SimPetoi, SimState
            self.sim_state = SimState(cfg, seed=a.seed)
            self.cam = SimCamera(cfg, self.sim_state)
            self.robot = SimPetoi(cfg, self.sim_state, self.log)
            K, dist = self.cam.intrinsics()
            self.K, self.dist, self.k_src = K, dist, "simulated camera"
            self.calib_file = C.path("calibration/sim_calibration.json")
            self.calib = None  # always recalibrate in sim
            return
        if a.replay:
            vid = a.replay if a.replay.endswith(".mp4") else os.path.join(a.replay, "raw.mp4")
            self.cam = VideoFileCamera(vid)
            calib_file = os.path.join(os.path.dirname(vid), "calibration.json")
            self.calib_file = calib_file if os.path.exists(calib_file) else C.path("calibration/calibration.json")
        else:
            self.cam = Camera(cfg.camera)
            self.calib_file = C.path("calibration/calibration.json")
        frame, _ = self.cam.read()
        h, w = frame.shape[:2]
        self.K, self.dist, self.k_src = load_intrinsics(C.path(cfg.camera.intrinsics_file), w, h, cfg.camera.hfov_deg)
        print(f"[vision] intrinsics: {self.k_src}")
        if self.mode != "calibrate" and os.path.exists(self.calib_file):
            cal = Calibration.load(self.calib_file)
            if tuple(cal.image_size) != (w, h):
                print(f"[vision] calibration was made at {cal.image_size}, camera gives {(w, h)}: recalibrating")
            else:
                self.calib = cal
                print(f"[vision] loaded {self.calib_file} (camera at {cal.C.round(0)} mm, rms {cal.rms_mm:.2f} mm)")
        if self.mode in ("run", "teleop") and not a.replay and not a.no_robot:
            self.robot = PetoiSerial(cfg, self.log)
        else:
            self.robot = NullPetoi(cfg, self.log)

    # ---------------------------------------------------------------- calibration
    def _calibrate_step(self, frame, dets):
        if not hasattr(self, "acc"):
            self.acc = CornerAccumulator(self.corner_ids, 10 if self.sim else 30)
        self.acc.add(dets)
        if self.acc.ready():
            h, w = frame.shape[:2]
            cal = Calibration.from_corners(self.acc.centres(), self.cfg.markers.corners, self.K, self.dist, (w, h))
            cal.save(self.calib_file)
            if self.log.enabled:
                cal.save(os.path.join(self.log.dir, "calibration.json"))
            self.calib = cal
            del self.acc
            self.log.event(self.clock.now(), "CALIB",
                           f"saved {os.path.basename(self.calib_file)}: camera at ({cal.C[0]:.0f}, {cal.C[1]:.0f}, "
                           f"{abs(cal.C[2]):.0f}) mm, corner fit {cal.rms_mm:.2f} mm, intrinsics {self.k_src}"
                           + (", arena frame mirrored (handled)" if cal.mirrored else ""))
            return True
        return False

    # ---------------------------------------------------------------- main loop
    def run(self):
        cfg, a = self.cfg, self.args
        self._open_devices()
        self.grid = Grid(cfg)
        self.link = Link(cfg, self.log) if (cfg.link.enabled and not a.replay) else None
        self.viz = Viz(cfg, self.names)
        self.task = None
        if self.mode == "run":
            self.task = Task(cfg, self.world, self.grid, self.robot, self.log)
        if not self.headless:
            cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        auto_start = a.auto or (self.sim and self.headless)
        done_t = None
        quit_ = False
        t_start = self.clock.now()
        try:
            while not quit_:
                t = self.clock.now()
                self.log.set_time(t)
                if self.sim:
                    self.robot.step(self.clock.dt)
                frame, _ = self.cam.read()
                if frame is None:
                    break
                self.frames += 1
                dets = self.detector.detect(frame)
                for d in dets:
                    self.seen_count[d.id] = self.seen_count.get(d.id, 0) + 1
                extra = []
                if self.calib is None:
                    self._calibrate_step(frame, dets)
                    if self.calib is None:
                        p = self.acc.progress()
                        extra = ["CALIBRATING: show all four corner markers",
                                 "corners seen: " + "  ".join(f"{k}:{'ok' if v >= self.acc.n else v}" for k, v in sorted(p.items()))]
                        img = self.viz.overlay(frame, dets, None, None, extra)
                        quit_ = self._show(img, None)
                        self.clock.tick()
                        continue
                    self.viz.calib = self.calib
                    if self.task is not None:
                        self.task.follower.flip ^= bool(self.calib.mirrored)
                        self.task.calib = self.calib
                obs = {}
                for d in dets:
                    if d.id in self.corner_ids or d.id not in self.names:
                        continue
                    x, y, th = self.calib.marker_pose(d, self.world.height(d.id), cfg.markers.heading_offset.get(d.id, 0))
                    obs[d.id] = (x, y, th, d.size_px)
                self.world.update(obs, t)
                if self.link:
                    self.world.link_status = self.link.poll()
                if self.frames % 20 == 0:
                    self.warn = "Camera moved? Corner markers shifted - press C to recalibrate" \
                        if self.calib.camera_moved(dets, self.corner_ids, 8.0 if not self.sim else 1e9) else None
                if self.task is not None:
                    if auto_start and self.task.state == "IDLE":
                        self.task.start(t)
                    self.task.tick(t)
                    if self.task.state in ("DONE", "FAIL") and done_t is None:
                        done_t = t
                if self.link:
                    self.link.send(self.world, self.task or _NoTask(), self.names)
                    extra.append(f"Pocketbot link: {'online' if self.link.online else 'offline (vision only)'}")
                if self.warn:
                    extra.append(self.warn)
                if self.mode == "teleop":
                    extra += self._teleop_info()
                if self.mode in ("view", "calibrate") or a.replay:
                    extra += self._view_info()
                img = self.viz.overlay(frame, dets, self.world, self.task, extra)
                panel = self.viz.map_panel(img.shape[0], self.world, self.task, self.grid) if cfg.display.show_map else None
                full = self.viz.compose(img, panel, 1.0)
                self.log.poses_row(self.frames, self.world, self.names, self.task.state if self.task else self.mode)
                self.log.video(frame, full)
                quit_ = self._show(full, t)
                if self.headless and done_t is not None and t - done_t > 2.0:
                    break
                if a.max_time and t - t_start > a.max_time:
                    self.log.event(t, "STOP", f"max time {a.max_time}s reached")
                    break
                self.clock.tick()
        except KeyboardInterrupt:
            print("\n[app] interrupted")
        finally:
            if self.robot:
                self.robot.stop()
            if self.task is not None and self.task.result is None and self.task.state != "IDLE":
                self.task.reason = self.task.reason or "aborted by user"
            last = locals().get("full")
            self.log.snapshot(last, "final_frame.png")
            self.log.close(self._summary())
            if self.robot:
                self.robot.close()
            self.cam.close()
            if self.link:
                self.link.close()
            if not self.headless:
                cv2.destroyAllWindows()
        return 0 if (self.task is None or self.task.result == "SUCCESS") else 1

    # ---------------------------------------------------------------- UI
    def _show(self, img, t):
        if self.headless:
            return False
        scale = self.cfg.display.window_scale
        cv2.imshow(WIN, cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale != 1 else img)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            return True
        if k == ord("c") and (self.task is None or self.task.state in ("IDLE", "DONE", "FAIL")):
            self.calib = None
            self.log.event(self.clock.now(), "CALIB", "recalibration requested")
        task = self.task
        if task is not None and t is not None:
            if k == ord(" "):
                task.start(t)
            elif k == ord("p"):
                task.toggle_pause()
            elif k == ord("s"):
                task.toggle_estop()
                self.log.event(t, "ESTOP", "on" if task.estop else "off")
            elif k == ord("r"):
                task.reset()
                self.log.event(t, "TASK", "reset")
        if self.mode == "teleop" and t is not None:
            keymap = {ord("w"): "forward", ord("e"): "slow_forward", ord("x"): "backward", ord("a"): "turn_left",
                      ord("d"): "turn_right", ord(" "): "stop", ord("r"): "rest"}
            if k in keymap:
                self.robot.command(keymap[k])
            elif k == ord("p"):
                self.robot.skill("pick")
            elif k == ord("o"):
                self.robot.skill("place")
        return False

    def _teleop_info(self):
        w, m = self.world, self.cfg.markers
        p = w.get(m.petoi.id)
        lines = ["TELEOP  W walk  E crawl  X back  A/D turn  SPACE stop  P pick  O put  R rest  Q quit"]
        if p is None:
            return lines + ["Petoi marker not visible"]
        for name in ("cylinder", "target"):
            o = w.get(m[name].id)
            if o is not None:
                d = math.dist((p.x, p.y), (o.x, o.y))
                err = math.degrees(math.atan2(o.y - p.y, o.x - p.x) - p.theta)
                err = (err + 180) % 360 - 180
                key = "grip_standoff" if name == "cylinder" else "place_standoff"
                lines.append(f"{name}: distance {d:.0f} mm, heading error {err:+.0f} deg  -> petoi.{key}: {d:.0f}")
        pb = w.get(m.pocketbot.id)
        if pb is not None:
            lines.append(f"pocketbot: {math.dist((p.x, p.y), (pb.x, pb.y)):.0f} mm away, speed {pb.speed:.0f} mm/s")
        return lines

    def _view_info(self):
        lines = [f"frames {self.frames}   detection rate: " + "  ".join(
            f"{self.names.get(i, i)}:{100 * self.seen_count.get(i, 0) / max(self.frames, 1):.0f}%"
            for i in sorted(self.names) if i not in self.corner_ids)]
        if self.mode == "calibrate" and self.calib is not None:
            lines.append(f"CALIBRATED  camera height {abs(self.calib.C[2]):.0f} mm. Check positions with a tape "
                         f"measure. C = redo, Q = quit")
        return lines

    def _summary(self):
        s = {"mode": self.mode, "sim": self.sim, "frames": self.frames,
             "detection_rate": {self.names.get(i, str(i)): round(self.seen_count.get(i, 0) / max(self.frames, 1), 3)
                                for i in sorted(self.names)}}
        if self.calib is not None:
            s["camera_position_mm"] = [round(v, 1) for v in self.calib.C]
        t = self.task
        if t is not None:
            reasons = {}
            for _, r in t.replans:
                reasons[r] = reasons.get(r, 0) + 1
            s.update({"result": t.result or ("not started" if t.state == "IDLE" else "aborted"),
                      "reason": t.reason, "final_state": t.state, "time_s": round(t.elapsed, 1),
                      "replans": len(t.replans), "replan_reasons": reasons,
                      "safety_stops": len(t.safety_events),
                      "safety_reasons": sorted({r.split(' (')[0] for _, r in t.safety_events}),
                      "retries": t.retries, "check": t.check_info})
        if self.sim:
            st = self.sim_state
            s["sim_truth"] = {"cylinder_state": st.cyl_state, "cylinder": [round(v) for v in st.cyl],
                              "target": st.target, "pocketbot_contacts": st.collisions,
                              "pocketbot_mode": st.pb_mode}
        return s


class _NoTask:
    path = None
    state = "VIEW"
    estop = False
