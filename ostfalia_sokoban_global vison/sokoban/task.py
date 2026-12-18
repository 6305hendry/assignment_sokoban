"""Task state machine + safety layer.

States: LOCATE -> APPROACH -> ALIGN -> GRIP -> CARRY -> ALIGN_TARGET -> PLACE -> CHECK -> DONE
        any state -> FAIL after max_retries or the global timeout.

Every state has one goal, one camera-based success check and a timeout.
Subsumption (Baltes, ICARCV 2000): the safety layer sits above the task and can veto any
motion: e-stop, Petoi marker lost, or the Pocketbot too close in the direction of motion.
"""
import math
import time

from . import planner as pl
from .controller import PathFollower, heading_error_to, motion_direction

ACTIVE = ("LOCATE", "APPROACH", "ALIGN", "GRIP", "CARRY", "ALIGN_TARGET", "PLACE", "CHECK")


class Task:
    def __init__(self, cfg, world, grid, robot, log, mirrored=False):
        self.cfg, self.world, self.grid, self.robot, self.log = cfg, world, grid, robot, log
        m = cfg.markers
        self.ids = dict(petoi=m.petoi.id, pocketbot=m.pocketbot.id, cylinder=m.cylinder.id, target=m.target.id)
        self.follower = PathFollower(cfg, mirrored)
        self.mirrored = mirrored
        self.reset()

    # ------------------------------------------------------------------ control API
    def reset(self):
        self.state = "IDLE"
        self.status = "Press SPACE to start"
        self.result = None          # "SUCCESS" / "FAIL"
        self.reason = ""
        self.t0 = None
        self.state_t = 0.0
        self.sub = None
        self.sub_t = 0.0
        self.pulse = None
        self.path = None
        self.standoff = None
        self.pre = None
        self.need_replan = None
        self.next_plan_t = 0.0
        self.no_path_since = None
        self.yield_until = 0.0
        self.yield_cmd = None
        self.replans = []           # (t, reason)
        self.safety_events = []     # (t, reason)
        self.retries = {}
        self.cyl_ref = None
        self.target_ref = None
        self.cyl_size0 = None
        self.ok_since = None
        self.check_info = {}
        self.paused = False
        self.estop = False
        self.link_estop = False
        self.safety_msg = None
        self._was_halted = False
        self.resume_t = 0.0
        self.last_t = None
        self.obstacles = []
        self.robot_radius = self.cfg.petoi.radius
        self.world.detach()
        m = self.cfg.markers
        self.world.set_height(m.cylinder.id, m.cylinder.height)

    def start(self, t):
        if self.state in ("IDLE", "DONE", "FAIL"):
            if self.state != "IDLE":
                self.reset()
            self.t0 = t
            self.log.event(t, "TASK", "start")
            self.enter("LOCATE", t)

    def toggle_pause(self):
        self.paused = not self.paused
        self.robot.stop()

    def toggle_estop(self):
        self.estop = not self.estop
        self.robot.stop()

    @property
    def elapsed(self):
        return 0.0 if self.t0 is None else (self.last_t or self.t0) - self.t0

    # ------------------------------------------------------------------ helpers
    def enter(self, state, t, why=""):
        self.log.event(t, "STATE", f"{self.state} -> {state}" + (f" ({why})" if why else ""))
        self.state, self.state_t, self.sub, self.pulse = state, t, None, None
        if state in ("APPROACH", "CARRY"):
            self.need_replan, self.next_plan_t = f"enter {state}", t
            self.path = None
        if state in ("DONE", "FAIL"):
            self.robot.stop()

    def fail(self, t, reason):
        self.result, self.reason = "FAIL", reason
        self.status = f"FAIL: {reason}"
        self.enter("FAIL", t, reason)
        self.log.event(t, "RESULT", f"FAIL {reason}")

    def retry(self, t, reason, goto):
        n = self.retries.get(self.state, 0) + 1
        self.retries[self.state] = n
        self.log.event(t, "RETRY", f"{self.state} retry {n}: {reason}")
        if n > self.cfg.safety.max_retries:
            self.fail(t, f"{reason} ({self.state}, {n - 1} retries)")
        else:
            self.enter(goto, t, f"retry {n}: {reason}")

    def drive(self, cmd, t):
        """Send a motion command through the safety layer."""
        p = self.world.get(self.ids["petoi"])
        danger = self._pocketbot_danger(p, cmd)
        if danger:
            self._halt(t, danger)
            return False
        self.robot.command(cmd)
        return True

    def _pocketbot_danger(self, p, cmd):
        pb = self.world.get(self.ids["pocketbot"])
        if p is None or pb is None or cmd == "stop":
            return None
        d = math.dist((p.x, p.y), (pb.x, pb.y))
        stop_d = self.cfg.safety.pocketbot_stop_dist
        if d >= stop_d:
            return None
        # Inside stop_dist:
        #  * the Pocketbot is driving towards us             -> stop (it may not have seen us)
        #  * we would move towards it and are inside the hard limit -> stop
        # A parked Pocketbot further away than the hard limit is left to the planner,
        # which keeps its own clearance; otherwise a parked robot next to the cylinder
        # would block the task forever.
        hard = self.cfg.markers.pocketbot.radius + self.cfg.petoi.radius * 0.6 + 20
        to_pb = ((pb.x - p.x) / max(d, 1), (pb.y - p.y) / max(d, 1))
        md = motion_direction(cmd, p)
        moving_toward = md is not None and (md[0] * to_pb[0] + md[1] * to_pb[1]) > 0.3
        pb_coming = (pb.vx * -to_pb[0] + pb.vy * -to_pb[1]) > 25
        if pb_coming and (md is not None or d < hard):
            return f"Pocketbot too close and approaching ({d:.0f} mm)"
        if moving_toward and d < hard:
            return f"Pocketbot too close ({d:.0f} mm)"
        return None

    def _halt(self, t, msg):
        self.robot.stop()
        key = msg.split(" (")[0]
        last = self.safety_events[-1] if self.safety_events else (-1e9, "")
        if last[1].split(" (")[0] != key or t - last[0] > 3.0:
            self.log.event(t, "SAFETY", msg)
            self.safety_events.append((t, msg))
        self.safety_msg = msg.split(" (")[0]
        self._was_halted = True

    def _plan(self, t, reason):
        w, ids, cfg = self.world, self.ids, self.cfg
        p = w.get(ids["petoi"])
        if p is None:
            return
        carrying = self.state == "CARRY"
        obj_name = "target" if carrying else "cylinder"
        if carrying:
            obj = self._target_pose()
        else:
            c = w.get(ids["cylinder"])
            obj = None if c is None else (c.x, c.y)
        if obj is None:
            self.status = f"{obj_name} not visible"
            return
        standoff = cfg.petoi.place_standoff if carrying else cfg.petoi.grip_standoff
        # plan with a little extra clearance, check with the normal one (hysteresis, fewer replans)
        self.grid.build(self.obstacles, self.robot_radius + cfg.planner.get("plan_extra_clearance", 30))
        res = pl.choose_standoff(self.grid, (p.x, p.y), (obj[0], obj[1]), standoff,
                                 cfg.petoi.approach_extra, cfg.planner.approach_directions)
        self.next_plan_t = t + 0.5
        if res is None:
            # second try with relaxed clearance: Pocketbot as a plain circle, no extra margins
            relaxed = []
            for ob in self.obstacles:
                if ob.name == "pocketbot":
                    relaxed.append(pl.Obstacle("circle", ob.a, cfg.markers.pocketbot.radius + 10, name="pocketbot"))
                elif ob.name != "pocketbot_goal":
                    relaxed.append(ob)
            self.grid.build(relaxed, self.robot_radius)
            res = pl.choose_standoff(self.grid, (p.x, p.y), (obj[0], obj[1]), standoff,
                                     cfg.petoi.approach_extra, cfg.planner.approach_directions)
            if res is not None:
                reason += " (relaxed clearance)"
        if res is None:
            if self.no_path_since is None:
                self.no_path_since = t
            self.path = None
            self.status = "No free path - waiting"
            self.log.event(t, "PLAN", f"no path to {obj_name} ({reason})")
            self.next_plan_t = t + 1.0
            return
        self.no_path_since = None
        self.path, self.standoff, self.pre = res
        self.follower.set_path(self.path)
        self.need_replan = None
        self.replans.append((t, reason))
        self.log.event(t, "PLAN", f"{reason}: {len(self.path)} waypoints, {pl.path_length(self.path):.0f} mm "
                                  f"-> {obj_name} stand-off ({self.standoff[0]:.0f},{self.standoff[1]:.0f})")
        self.log.plan(t, self.state, reason, self.path, self.standoff)

    def _target_pose(self):
        tgt = self.world.get(self.ids["target"])
        if tgt is not None and tgt.seen:
            if self.target_ref is None or math.dist((tgt.x, tgt.y), self.target_ref) > self.cfg.safety.object_moved_replan:
                self.target_ref = (tgt.x, tgt.y)
        return self.target_ref

    def _update_obstacles(self):
        w, ids, cfg = self.world, self.ids, self.cfg
        obs = []
        pb = w.get(ids["pocketbot"])
        obs += pl.pocketbot_obstacle(cfg, pb, w.link_status)
        tgt = self._target_pose()
        if tgt is not None:
            obs.append(pl.Obstacle("circle", tgt, cfg.markers.target.radius, name="target"))
        if self.state != "CARRY":
            c = w.get(ids["cylinder"])
            if c is not None:
                obs.append(pl.cylinder_obstacle(cfg, c, "cylinder"))
        self.obstacles = obs
        self.robot_radius = cfg.petoi.radius + (cfg.petoi.carry_extra_radius if self.state in ("CARRY", "ALIGN_TARGET") else 0)

    # ------------------------------------------------------------------ main tick
    def tick(self, t):
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        self.link_estop = bool((self.world.link_status or {}).get("estop"))
        self._update_obstacles()
        if self.state not in ACTIVE:
            if self.state in ("DONE", "FAIL", "IDLE"):
                self.robot.stop()
            return

        # ---------- layer 0: stops that freeze the whole task (time does not count)
        in_skill = self.sub in ("picking", "placing")
        halt = None
        if self.estop or self.link_estop:
            halt = "E-STOP" + (" (from Pocketbot link)" if self.link_estop and not self.estop else "")
        elif self.paused:
            halt = "PAUSED"
        elif not in_skill and self.world.age(self.ids["petoi"]) > self.cfg.safety.petoi_lost_s and self.state != "LOCATE":
            halt = "Petoi marker lost"
        if halt:
            self.state_t += dt
            self.sub_t += dt
            if self.t0 is not None:
                self.t0 += dt
            if self.pulse:
                self.pulse = None
            self._halt(t, halt)
            self.status = halt
            return
        if self._was_halted:
            # Pocketbot halts are cleared by drive() succeeding; others clear here
            self._was_halted = False
            self.safety_msg = None
            self.resume_t = t + 1.0
            if self.state in ("APPROACH", "CARRY"):
                self.need_replan = "resume after safety stop"

        if t < self.resume_t:
            self.robot.stop()
            self.status = "safety stop - waiting 1 s"
            return

        # ---------- timeouts
        if t - self.t0 > self.cfg.safety.task_timeout_s:
            self.fail(t, "task timeout" + (" (no free path, Pocketbot blocking)" if self.no_path_since else ""))
            return
        to = self.cfg.safety.state_timeouts.get(self.state)
        if to and t - self.state_t > to:
            if self.state == "CHECK":
                self._check_timeout(t)
            else:
                back = {"ALIGN": "APPROACH", "ALIGN_TARGET": "CARRY", "GRIP": "ALIGN", "PLACE": "ALIGN_TARGET"}
                why = f"timeout in {self.state}" + (" (no free path)" if self.no_path_since else "")
                self.retry(t, why, back.get(self.state, self.state))
            return

        getattr(self, "s_" + self.state.lower())(t)

    # ------------------------------------------------------------------ states
    def s_locate(self, t):
        w, ids = self.world, self.ids
        missing = [n for n in ("petoi", "cylinder", "target") if w.get(ids[n], 0.5) is None]
        if missing:
            self.status = "Looking for: " + ", ".join(missing)
            self.robot.stop()
            return
        c, g = w.get(ids["cylinder"]), w.get(ids["target"])
        self.cyl_ref = (c.x, c.y)
        self.target_ref = (g.x, g.y)
        self.cyl_size0 = (c.size_px, (c.x, c.y))
        pb = w.get(ids["pocketbot"])
        self.log.event(t, "LOCATE", f"cylinder ({c.x:.0f},{c.y:.0f}) target ({g.x:.0f},{g.y:.0f}) "
                                    f"pocketbot {'(%.0f,%.0f)' % (pb.x, pb.y) if pb else 'not seen'}")
        self.enter("APPROACH", t)

    def _follow(self, t, obj_xy, ref_attr, next_state):
        w, ids, cfg = self.world, self.ids, self.cfg
        p = w.get(ids["petoi"])
        if obj_xy is None:
            self.status = "object not visible"
            self.robot.stop()
            return
        ref = getattr(self, ref_attr)
        if ref is not None and math.dist(obj_xy, ref) > cfg.safety.object_moved_replan:
            setattr(self, ref_attr, tuple(obj_xy))
            self.need_replan = self.need_replan or "object moved"
        if self.path is not None and self.need_replan is None:
            self.grid.build(self.obstacles, self.robot_radius)
            if self.grid.path_blocked(self.path, max(0, self.follower.idx - 1)):
                pb = w.get(ids["pocketbot"])
                near = pb is not None and pl.dist_to_path((pb.x, pb.y), self.path, self.follower.idx) < \
                    self.grid.inflate + cfg.markers.pocketbot.radius + cfg.planner.pocketbot_margin + 100
                self.need_replan = "Pocketbot zone overlaps path" if near else "path blocked"
            elif pl.dist_to_path((p.x, p.y), self.path, self.follower.idx) > cfg.safety.drift_replan:
                self.need_replan = "drift off path"
        if self.need_replan and t >= self.next_plan_t:
            self._plan(t, self.need_replan)
        if self.path is None:
            self._maybe_yield(t, p)
            return
        cmd, arrived = self.follower.step(p)
        if arrived:
            self.robot.stop()
            self.enter(next_state, t)
            return
        if self.drive(cmd, t):
            self.safety_msg = None
            self.status = f"{cmd} -> waypoint {self.follower.idx}/{len(self.path) - 1}"
        else:
            self.status = self.safety_msg
            self.need_replan = self.need_replan or "Pocketbot safety stop"

    def _maybe_yield(self, t, p):
        """Deadlock breaker: if no path exists for a while because the Pocketbot blocks the
        only corridor (and may itself be waiting for us), step away from it to make room."""
        if t < self.yield_until:
            if not self.drive(self.yield_cmd, t):
                self.yield_until = 0.0
            return
        self.robot.stop()
        pb = self.world.get(self.ids["pocketbot"])
        if self.no_path_since is None or pb is None or t - self.no_path_since < 4.0:
            return
        if math.dist((p.x, p.y), (pb.x, pb.y)) > self.cfg.safety.pocketbot_stop_dist + 200:
            self.status = "No free path: Pocketbot blocks the way - waiting for it to move"
            return
        to_pb = math.atan2(pb.y - p.y, pb.x - p.x)
        ahead = math.cos(to_pb - p.theta) > 0
        cand = "backward" if ahead else "forward"
        md = motion_direction(cand, p)
        nxt = (p.x + md[0] * 80, p.y + md[1] * 80)
        if self.grid.wall_dist[self.grid.cell(nxt)] < self.robot_radius * 0.8 if self.grid.inside(self.grid.cell(nxt)) else True:
            cand = self.follower.turn_cmd(1.0)  # cannot move away, turn so a later step can
        self.yield_cmd, self.yield_until = cand, t + 1.5
        self.no_path_since = t
        self.need_replan = "after yielding to Pocketbot"
        self.log.event(t, "YIELD", f"no path for 4 s, Pocketbot at {math.dist((p.x, p.y), (pb.x, pb.y)):.0f} mm: {cand}")

    def s_approach(self, t):
        c = self.world.get(self.ids["cylinder"])
        self._follow(t, None if c is None else (c.x, c.y), "cyl_ref", "ALIGN")

    def s_carry(self, t):
        w, ids, cfg = self.world, self.ids, self.cfg
        p, c = w.get(ids["petoi"]), w.get(ids["cylinder"])
        if c is not None and c.seen and not c.attached and p is not None:
            if math.dist((p.x, p.y), (c.x, c.y)) > cfg.petoi.grip_standoff + 100 and c.speed < 20:
                w.detach()
                w.set_height(ids["cylinder"], cfg.markers.cylinder.height)
                self.retry(t, "cylinder fell", "LOCATE")
                return
        self._follow(t, self._target_pose(), "target_ref", "ALIGN_TARGET")

    def _align(self, t, obj_xy, standoff, next_state, back_state):
        cfg, w = self.cfg, self.world
        c = cfg.control
        if self.pulse:
            cmd, t_move, t_settle = self.pulse
            if t < t_move:
                if not self.drive(cmd, t):
                    self.pulse = None
                    self.status = self.safety_msg
            elif t < t_settle:
                self.robot.stop()
            else:
                self.pulse = None
            return
        p = w.get(self.ids["petoi"])
        if obj_xy is None or not w.seen_now(self.ids["petoi"]):
            self.robot.stop()
            self.status = "waiting for a clear view"
            return
        d = math.dist((p.x, p.y), obj_xy)
        err = heading_error_to(p, obj_xy)
        derr = d - standoff
        if d > standoff + 1.8 * cfg.petoi.approach_extra + 60:
            self.retry(t, "drifted away during align", back_state)
            return
        self.status = f"align: dist err {derr:+.0f} mm, heading err {math.degrees(err):+.0f} deg"
        if abs(math.degrees(err)) > cfg.petoi.grip_angle_tol:
            scale = min(1.0, max(0.4, abs(math.degrees(err)) / 30.0))
            self._pulse(t, self.follower.turn_cmd(err), c.pulse_time * scale)
        elif abs(derr) > cfg.petoi.grip_pos_tol:
            scale = min(1.0, max(0.4, abs(derr) / 60.0))
            self._pulse(t, "slow_forward" if derr > 0 else "backward", c.pulse_time * scale)
        else:
            self.robot.stop()
            self.log.event(t, "ALIGN", f"reached stand-off: dist {d:.0f} mm, heading err {math.degrees(err):+.1f} deg")
            self.enter(next_state, t)

    def _pulse(self, t, cmd, dur):
        self.pulse = (cmd, t + dur, t + dur + self.cfg.control.pulse_settle)
        if not self.drive(cmd, t):
            self.pulse = None

    def s_align(self, t):
        c = self.world.get(self.ids["cylinder"])
        self._align(t, None if c is None else (c.x, c.y), self.cfg.petoi.grip_standoff, "GRIP", "APPROACH")

    def s_align_target(self, t):
        self._align(t, self._target_pose(), self.cfg.petoi.place_standoff, "PLACE", "CARRY")

    def s_grip(self, t):
        w, ids, cfg = self.world, self.ids, self.cfg
        if self.sub is None:
            self.robot.skill("pick")
            self.sub, self.sub_t = "picking", t
            self.status = "gripping (pick skill)"
            return
        if self.sub == "picking":
            if t - self.sub_t < cfg.commands.pick_duration:
                return
            if not cfg.control.grip_check:
                return self._gripped(t, "not checked (grip_check off)")
            p, c = w.get(ids["petoi"]), w.get(ids["cylinder"], 0.3)
            self.grip_ref = ((p.x, p.y) if p else None, (c.x, c.y) if c else None)
            self.sub, self.sub_t = "check_back", t
            return
        if self.sub == "check_back":
            if t - self.sub_t < cfg.control.grip_check_time:
                self.status = "grip check: walking back"
                self.robot.command("backward")
                return
            self.robot.stop()
            self.sub, self.sub_t = "check_settle", t
            return
        if self.sub == "check_settle":
            if t - self.sub_t < cfg.control.pulse_settle:
                return
            p, c = w.get(ids["petoi"]), w.get(ids["cylinder"], 0.3)
            p0, c0 = self.grip_ref
            if p is None or p0 is None:
                return self._gripped(t, "not verified (Petoi not visible)")
            mp = math.dist(p0, (p.x, p.y))
            if c is None or c0 is None:
                return self._gripped(t, "not verified (cylinder marker hidden by the arm)")
            mc = math.dist(c0, (c.x, c.y))
            if mp < 20:
                return self._gripped(t, f"not verified (Petoi moved only {mp:.0f} mm)")
            if mc >= 0.5 * mp:
                return self._gripped(t, f"cylinder followed ({mc:.0f} of {mp:.0f} mm)")
            self.log.event(t, "GRIP", f"missed: cylinder moved {mc:.0f} mm, Petoi {mp:.0f} mm")
            self.retry(t, "grip missed", "ALIGN")

    def _gripped(self, t, how):
        cfg, ids = self.cfg, self.ids
        self.log.event(t, "GRIP", f"gripped, {how}")
        self.world.attach_to(ids["cylinder"], ids["petoi"])
        self.world.set_height(ids["cylinder"], cfg.markers.cylinder.get("carry_height", cfg.markers.cylinder.height + 40))
        self.enter("CARRY", t)

    def s_place(self, t):
        cfg, ids, w = self.cfg, self.ids, self.world
        if self.sub is None:
            self.target_ref = self._target_pose()
            self.robot.skill("place")
            self.sub, self.sub_t = "placing", t
            self.status = "placing (put skill)"
            return
        if self.sub == "placing":
            if t - self.sub_t < cfg.commands.place_duration:
                return
            w.detach()
            w.set_height(ids["cylinder"], cfg.markers.target.height + cfg.markers.cylinder.height)
            self.sub, self.sub_t = "backoff", t
            return
        if self.sub == "backoff":
            if t - self.sub_t < cfg.control.backoff_time:
                self.status = "backing off"
                self.drive("backward", t)
                return
            self.robot.stop()
            self.sub, self.sub_t = "settle", t
            return
        if t - self.sub_t >= cfg.control.pulse_settle:
            self.enter("CHECK", t)

    def _stack_checks(self):
        cfg, ids, w = self.cfg, self.ids, self.world
        c = w.get(ids["cylinder"], 0.3)
        info = {"cylinder_seen": c is not None and c.seen}
        if c is None or self.target_ref is None:
            return False, info
        d = math.dist((c.x, c.y), self.target_ref)
        info["dist_mm"] = round(d, 1)
        info["pos_ok"] = d <= cfg.success.position_tol
        hidden = w.age(ids["target"]) > 0.3
        info["target_hidden"] = hidden
        ok = info["pos_ok"] and (hidden or not cfg.success.require_target_hidden)
        if cfg.success.use_height_check and self.cyl_size0 and getattr(self, "calib", None) and c.size_px:
            s0, xy0 = self.cyl_size0
            m = cfg.markers
            d0 = self.calib.camera_distance(xy0, m.cylinder.height)
            s_floor = s0 * d0 / self.calib.camera_distance((c.x, c.y), m.cylinder.height)
            s_stack = s0 * d0 / self.calib.camera_distance((c.x, c.y), m.cylinder.height + m.target.height)
            frac = (c.size_px - s_floor) / max(s_stack - s_floor, 1e-6)
            info["height_frac"] = round(frac, 2)
            info["height_ok"] = frac >= cfg.success.height_ratio_tol
            ok = ok and info["height_ok"]
        return ok, info

    def s_check(self, t):
        self.robot.stop()
        ok, info = self._stack_checks()
        self.check_info = info
        self.status = "checking stack: " + ", ".join(f"{k}={v}" for k, v in info.items())
        if ok:
            if self.ok_since is None:
                self.ok_since = t
            if t - self.ok_since >= self.cfg.success.hold_s:
                self.result = "SUCCESS"
                self.status = "SUCCESS: cylinder stacked on target"
                self.log.event(t, "RESULT", f"SUCCESS {info}")
                self.enter("DONE", t)
        else:
            self.ok_since = None

    def _check_timeout(self, t):
        ok, info = self._stack_checks()
        self.log.event(t, "CHECK", f"failed checks {info}")
        if info.get("cylinder_seen") and info.get("dist_mm", 0) > self.cfg.success.position_tol:
            self.world.set_height(self.ids["cylinder"], self.cfg.markers.cylinder.height)
            self.retry(t, "cylinder not on target", "LOCATE")
        else:
            self.fail(t, f"stack check failed {info}")
