"""Hardware execution adapters; live operation is deliberately opt-in."""

# This logic/func is from firmware/programs/irforwarding.c and
# firmware/programs/sokoban1.c; modified by the Sokoban integration for PC serial,
# state verification, and planner-forward -> firmware-push/retreat translation.
import math
import os
import time

import pocketbot_planner as planner
from gvs.sokoban.planner import Grid, Obstacle
from gvs.sokoban.petoi import PetoiSerial


class PocketbotLink:
    """IR-forwarder byte framing from firmware/programs/irforwarding.c."""

    STAY, FORWARD, CW, CCW, FWD_PUSH, RETREAT = range(6)

    def __init__(self, cfg):
        ids = cfg["pocketbot"]["robot_ids"]
        if not 1 <= len(ids) <= planner.MAX_ROBOTS or any(value is None for value in ids):
            raise ValueError(f"Set pocketbot.robot_ids to 1..{planner.MAX_ROBOTS} EEPROM IDs before live execution.")
        ids = [int(value) for value in ids]
        if len(set(ids)) != len(ids):
            raise ValueError("Pocketbot EEPROM IDs must be different.")
        if any(not 0 <= value <= 255 for value in ids):
            raise ValueError("Pocketbot EEPROM IDs must fit in one byte (0..255).")
        try:
            import serial
        except ImportError as error:
            raise RuntimeError("pyserial is required for hardware execution; install requirements.txt.") from error
        self.cfg = cfg
        self.robot_ids = ids
        self.serial = serial.Serial(cfg["pocketbot"]["serial_port"], cfg["pocketbot"]["baud"], timeout=0.1)
        self.sequence_id = 0

    def close(self):
        self.serial.close()

    @classmethod
    def encode_packet(cls, robot_ids, commands, step_id, header, footer, framing):
        if not 1 <= len(robot_ids) <= planner.MAX_ROBOTS or len(commands) != len(robot_ids):
            raise ValueError(f"Expected matching robot IDs and commands for 1..{planner.MAX_ROBOTS} Pocketbots.")
        if len(set(robot_ids)) != len(robot_ids):
            raise ValueError("Pocketbot EEPROM IDs must be different.")
        if any(not 0 <= int(robot_id) <= 255 for robot_id in robot_ids):
            raise ValueError("Pocketbot EEPROM IDs must fit in one byte (0..255).")
        if not 0 <= step_id <= 15:
            raise ValueError("Pocketbot step ID must fit in four bits.")
        if not 1 <= framing <= 16:
            raise ValueError("Serial framing byte count must be between 1 and 16.")
        if any(not 0 <= int(command) <= cls.RETREAT for command in commands):
            raise ValueError("Pocketbot firmware command must be in the range 0..5.")
        if not 0 <= header <= 255 or not 0 <= footer <= 255:
            raise ValueError("Serial header and footer must fit in one byte.")
        payload = bytearray([0x02])
        for robot_id, command in zip(robot_ids, commands):
            payload.extend((int(robot_id), (step_id << 4) | int(command)))
        return bytes([header]) * framing + bytes(payload) + bytes([footer]) * framing

    def send(self, commands):
        packet = self.encode_packet(
            self.robot_ids, commands, self.sequence_id & 0x0F,
            self.cfg["pocketbot"]["serial_header"],
            self.cfg["pocketbot"]["serial_footer"],
            self.cfg["pocketbot"]["serial_framing_bytes"],
        )
        self.serial.write(packet)
        self.serial.flush()
        self.sequence_id += 1
        return packet


class PetoiController:
    """Visual-servo motion using the existing GVS Petoi serial/Bluetooth driver."""

    def __init__(self, cfg, gvs_cfg, vision):
        self.cfg, self.gvs_cfg, self.vision = cfg, gvs_cfg, vision
        self.robot = PetoiSerial(gvs_cfg)
        self.turn_flip = bool(vision.gvs_calibration.mirrored) ^ bool(gvs_cfg.control.invert_turn)
        # The Petoi may extend beyond the board boundary while reaching edge nodes.
        self.gvs_cfg.planner.wall_margin = -float(self.gvs_cfg.petoi.radius)
        self.grid = Grid(gvs_cfg)

    def close(self):
        self.robot.close()

    def _obstacles(self, target_node):
        obstacles = []
        state = self.vision.state()
        for pose in state["robots"]:
            if pose is not None:
                obstacles.append(Obstacle("circle", (pose["x"], pose["y"]),
                                          self.gvs_cfg.markers.pocketbot.radius, name="Pocketbot"))
        for cap in state["caps"]:
            if cap == target_node:
                continue
            xy = self.vision.node_to_xy(cap)
            obstacles.append(Obstacle("circle", xy, self.gvs_cfg.markers.cylinder.radius, name=f"cap {cap}"))
        return obstacles

    def _approach_path(self, target_node, phase):
        target = self.vision.node_to_xy(target_node)
        petoi = self.vision.state()["petoi"]
        if petoi is None or not petoi["seen"]:
            raise RuntimeError("Petoi marker must be visible before the Petoi moves.")
        self.grid.build(self._obstacles(target_node), self.gvs_cfg.petoi.radius)
        xmin, ymin = self.grid.xmin, self.grid.ymin
        xmax, ymax = self.grid.xmax, self.grid.ymax
        stand_off = float(self.gvs_cfg.petoi.grip_standoff if phase == "lift"
                          else self.gvs_cfg.petoi.place_standoff)
        candidates = [
            ((target[0] - stand_off, target[1]), 0.0),
            ((target[0] + stand_off, target[1]), math.pi),
            ((target[0], target[1] - stand_off), math.pi / 2),
            ((target[0], target[1] + stand_off), -math.pi / 2),
        ]
        paths = []
        for point, heading in candidates:
            if not (xmin <= point[0] <= xmax and ymin <= point[1] <= ymax):
                continue
            path = self.grid.astar((petoi["x"], petoi["y"]), point)
            if path:
                edge_distance = min(point[0] - xmin, xmax - point[0],
                                    point[1] - ymin, ymax - point[1])
                length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                paths.append((length + edge_distance * 0.25, path, heading))
        if not paths:
            raise RuntimeError(f"No safe Petoi approach path to cap/goal node {target_node}.")
        _, path, heading = min(paths, key=lambda value: value[0])
        return target, path, heading

    def _pose(self):
        self.vision.observe()
        key = self.vision.show()
        if key in (ord("q"), ord("s"), 27):
            self.robot.stop()
            raise RuntimeError("Operator requested an emergency stop.")
        pose = self.vision.state()["petoi"]
        if pose is None or not pose["seen"]:
            self.robot.stop()
            raise RuntimeError("Petoi marker lost; stopped the Petoi.")
        return pose

    def _turn_command(self, error):
        left = error > 0
        if self.turn_flip:
            left = not left
        return "turn_left" if left else "turn_right"

    def _turn_or_walk(self, target, final_heading=None):
        timeout = self.cfg["pocketbot"]["settle_timeout_s"]
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            pose = self._pose()
            dx, dy = target[0] - pose["x"], target[1] - pose["y"]
            distance = math.hypot(dx, dy)
            desired = final_heading if distance <= self.cfg["petoi"]["pose_tolerance_mm"] and final_heading is not None \
                else math.atan2(dy, dx)
            error = (desired - pose["theta"] + math.pi) % (2 * math.pi) - math.pi
            if distance <= self.cfg["petoi"]["pose_tolerance_mm"] and abs(error) <= math.radians(
                    self.cfg["petoi"]["heading_tolerance_deg"]):
                self.robot.stop()
                return
            if abs(error) > math.radians(self.gvs_cfg.control.turn_threshold_deg):
                self.robot.command(self._turn_command(error))
            elif distance > self.cfg["petoi"]["pose_tolerance_mm"]:
                self.robot.command("slow_forward" if distance < self.gvs_cfg.control.slow_radius else "forward")
            else:
                self.robot.command(self._turn_command(error))
            time.sleep(self.cfg["petoi"]["pulse_s"])
            self.robot.stop()
            time.sleep(self.cfg["petoi"]["settle_s"])
        self.robot.stop()
        raise TimeoutError(f"Petoi did not reach ({target[0]:.0f}, {target[1]:.0f}) mm in {timeout}s.")

    def _follow(self, path, heading=None):
        for point in path[1:]:
            self._turn_or_walk(point)
        if heading is not None:
            self._turn_or_walk(path[-1], heading)

    def _exit_to_outside(self, target, target_node):
        pose = self._pose()
        self.grid.build(self._obstacles(target_node), self.gvs_cfg.petoi.radius)
        xmin, ymin, xmax, ymax = self.grid.xmin, self.grid.ymin, self.grid.xmax, self.grid.ymax
        side = self.cfg["petoi"]["staging_side"]
        if side in ("west", "east"):
            edge_x = xmin if side == "west" else xmax
            edge_points = [(edge_x, ymin + i * (ymax - ymin) / 8) for i in range(9)]
        elif side in ("north", "south"):
            edge_y = ymin if side == "north" else ymax
            edge_points = [(xmin + i * (xmax - xmin) / 8, edge_y) for i in range(9)]
        else:
            raise ValueError(f"Unknown Petoi staging side {side!r}.")
        paths = []
        for point in edge_points:
            path = self.grid.astar((pose["x"], pose["y"]), point)
            if path:
                length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                paths.append((length, path))
        if not paths:
            raise RuntimeError("No obstacle-free route from the cap/goal to the configured outside edge.")
        _, path = min(paths, key=lambda value: value[0])
        self._follow(path)
        self._turn_or_walk(self._outside_staging_point(target))

    def _outside_staging_point(self, target):
        side = self.cfg["petoi"]["staging_side"]
        margin = self.cfg["petoi"]["outside_margin_mm"]
        xmin, ymin = self.grid.xmin, self.grid.ymin
        xmax, ymax = self.grid.xmax, self.grid.ymax
        if side == "west":
            return xmin - margin, max(ymin, min(ymax, target[1]))
        if side == "east":
            return xmax + margin, max(ymin, min(ymax, target[1]))
        if side == "north":
            return max(xmin, min(xmax, target[0])), ymin - margin
        if side == "south":
            return max(xmin, min(xmax, target[0])), ymax + margin
        raise ValueError(f"Unknown Petoi staging side {side!r}.")

    def preposition_for_goal(self, goal_node):
        """Move only along the configured outside edge before the final Pocketbot step."""
        goal = self.vision.node_to_xy(goal_node)
        self._turn_or_walk(self._outside_staging_point(goal))

    def move_cap(self, step, held_cap, dry_run):
        target_node = int(step["cap"])
        if dry_run:
            print(f"[dry-run] Petoi {step['phase']} cap at node {target_node}; "
                  f"Pocketbots stay at their current nodes.")
            return target_node if step["phase"] == "lift" else None
        if step["phase"] == "lift" and held_cap is not None:
            raise RuntimeError("Petoi can hold only one cap; this plan requests another lift before a place.")
        target, path, heading = self._approach_path(target_node, step["phase"])
        self._follow(path, heading)
        if step["phase"] == "lift":
            self.robot.skill("pick")
            time.sleep(self.cfg["petoi"]["pick_duration_s"])
            self._exit_to_outside(target, target_node)
            return target_node
        self.robot.skill("place")
        time.sleep(self.cfg["petoi"]["place_duration_s"])
        self._exit_to_outside(target, target_node)
        return None


class Executor:
    """Translate planner actions into firmware commands and camera-verified steps."""

    def __init__(self, cfg, vision, live=False):
        self.cfg, self.vision = cfg, vision
        self.live = live
        self.pocketbot = None
        self._previous_robot_poses = None
        self._stable_robot_frames = 0
        gvs_cfg_path = cfg["vision"]["gvs_config"]
        from gvs.sokoban import config as gvs_config
        self.gvs_cfg = gvs_config.load(os.path.join(os.path.dirname(__file__), gvs_cfg_path))
        self.gvs_cfg.commands.pick = cfg["petoi"]["pick_token"]
        self.gvs_cfg.commands.place = cfg["petoi"]["place_token"]
        self.petoi = None

    @staticmethod
    def encode_solution_packets(solution, robot_ids, cfg):
        """Encode the solver's open-loop command sequence as IR-forwarder serial packets."""
        pocketbot_cfg = cfg["pocketbot"]
        return [
            list(PocketbotLink.encode_packet(
                robot_ids, commands, index & 0x0F,
                pocketbot_cfg["serial_header"], pocketbot_cfg["serial_footer"],
                pocketbot_cfg["serial_framing_bytes"],
            ))
            for index, commands in enumerate(solution["command_sequence"])
        ]

    def close(self):
        if self.petoi:
            self.petoi.close()
        if self.pocketbot:
            self.pocketbot.close()

    def _wait_until(self, predicate, description, timeout=None):
        timeout = timeout or self.cfg["pocketbot"]["settle_timeout_s"]
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.vision.observe()
            key = self.vision.show()
            if key in (ord("q"), ord("s"), 27):
                raise RuntimeError("Operator requested an emergency stop.")
            try:
                state = self.vision.board_state()
            except ValueError:
                time.sleep(0.1)
                continue
            if predicate(state):
                return state
            time.sleep(0.1)
        raise TimeoutError(f"Timed out waiting for {description}.")

    def _robots_stopped(self):
        tolerance = self.cfg["pocketbot"]["stopped_speed_mm_s"]
        poses = self.vision.state()["robots"]
        if any(pose is None or math.hypot(pose["vx"], pose["vy"]) > tolerance for pose in poses):
            self._previous_robot_poses = None
            self._stable_robot_frames = 0
            return False
        if self._previous_robot_poses is not None:
            position_delta = max(
                math.hypot(pose["x"] - previous["x"], pose["y"] - previous["y"])
                for pose, previous in zip(poses, self._previous_robot_poses)
            )
            angle_delta = max(
                abs((pose["theta"] - previous["theta"] + math.pi) % (2 * math.pi) - math.pi)
                for pose, previous in zip(poses, self._previous_robot_poses)
            )
            if (position_delta <= self.cfg["pocketbot"]["stationary_delta_mm"]
                    and angle_delta <= self.cfg["pocketbot"]["stationary_delta_rad"]):
                self._stable_robot_frames += 1
            else:
                self._stable_robot_frames = 0
        self._previous_robot_poses = [dict(pose) for pose in poses]
        return self._stable_robot_frames >= self.cfg["pocketbot"]["stationary_frames"]

    @staticmethod
    def _matches(actual, expected):
        return (sorted(actual["caps"]) == sorted(expected["caps"])
                and list(actual["robots"]) == [(int(n), int(d)) for n, d in expected["robots"]])

    @staticmethod
    def translate_ops(token, before):
        robot_count = len(before["robots"])
        width = max(2, robot_count)
        if len(token) != width + 1 or token[0] != "1":
            raise ValueError(f"Expected a {width + 1}-digit Pocketbot action token, got {token!r}.")
        commands = [int(value) for value in token[1:robot_count + 1]]
        if any(value not in range(4) for value in commands):
            raise ValueError(f"Invalid Pocketbot operation in token {token!r}.")
        if any(value != "0" for value in token[robot_count + 1:]):
            raise ValueError(f"Unused Pocketbot token digits must be zero in {token!r}.")
        pushers = []
        caps = set(before["caps"])
        for index, (node, heading) in enumerate(before["robots"]):
            if commands[index] == 1 and planner.neighbor(node, heading) in caps:
                commands[index] = PocketbotLink.FWD_PUSH
                pushers.append(index)
        return commands, pushers

    def _send_ops(self, token, before):
        commands, pushers = self.translate_ops(token, before)
        packet = self.pocketbot.send(commands) if self.live else None
        print(f"[executor] token {token} => firmware {commands}"
              + (f", packet {packet.hex(' ')}" if packet else " (dry-run)"))
        return pushers

    def _execute_car_step(self, token, before, expected):
        pushers = self._send_ops(token, before)
        if not self.live:
            return
        if pushers:
            def pushed_and_settled(actual):
                if sorted(actual["caps"]) != sorted(expected["caps"]):
                    return False
                return all(actual["robots"][i] == tuple(expected["robots"][i])
                           for i in range(len(actual["robots"])) if i not in pushers)
            self._wait_until(
                pushed_and_settled, "cap push and other Pocketbot movements",
                timeout=self.cfg["pocketbot"]["command_timeout_s"],
            )
            commands = [PocketbotLink.STAY] * len(before["robots"])
            for index in pushers:
                commands[index] = PocketbotLink.RETREAT
            self.pocketbot.send(commands)
        self._wait_until(lambda actual: self._matches(actual, expected),
                         "Pocketbots and caps to reach the planned state")
        self.pocketbot.send([PocketbotLink.STAY] * len(before["robots"]))
        self._wait_until(lambda actual: self._matches(actual, expected) and self._robots_stopped(),
                         "Pocketbots to stop on their nodes")

    def execute(self, solution):
        if len(solution["tokens"]) + 1 != len(solution["states"]):
            raise ValueError("Solution must contain exactly one more state than move tokens.")
        if self.live and len(solution["states"][0]["robots"]) != len(self.cfg["pocketbot"]["robot_ids"]):
            raise ValueError("Live plan robot count must match pocketbot.robot_ids.")
        if self.live and len(solution.get("lift", [])) > 1:
            raise RuntimeError(
                "The Petoi can hold one cap at a time, but this plan needs multiple early lifts. "
                "Use a plan with at most one lift or provide a physical cap staging mechanism."
            )
        if self.live:
            if self.cfg["petoi"]["transport"] != "bluetooth":
                raise ValueError("This configured Petoi link only supports Bluetooth SPP serial.")
            self.vision.observe()
            actual = self.vision.board_state()
            if not self._matches(actual, solution["states"][0]):
                raise RuntimeError("Observed initial positions do not match the solution; re-solve from current vision.")
            self.pocketbot = PocketbotLink(self.cfg)
            self.petoi = PetoiController(self.cfg, self.gvs_cfg, self.vision)
            self.pocketbot.send([PocketbotLink.STAY] * len(solution["states"][0]["robots"]))
            self._wait_until(
                lambda state: self._matches(state, solution["states"][0]) and self._robots_stopped(),
                "Pocketbots to stop at the initial nodes",
            )
        held_cap = None
        try:
            for index, token in enumerate(solution["tokens"]):
                before, expected = solution["states"][index], solution["states"][index + 1]
                if token[0] == "2":
                    if self.live:
                        self.pocketbot.send([PocketbotLink.STAY] * len(before["robots"]))
                        self._wait_until(
                            lambda state: self._matches(state, before) and self._robots_stopped(),
                            "Pocketbots to stay at their nodes before Petoi handling",
                        )
                    step = solution["steps"][index]
                    if step["phase"] == "lift" and held_cap is not None:
                        raise RuntimeError("The Petoi is already holding a cap. The planner scheduled another lift.")
                    if step["phase"] == "place" and held_cap is None:
                        raise RuntimeError("The solution requests a place but the Petoi is not holding a cap.")
                    if self.live:
                        actual = self.vision.board_state()
                        if list(actual["robots"]) != [(int(n), int(d)) for n, d in before["robots"]]:
                            raise RuntimeError("Pocketbots must be at the expected nodes before Petoi handling.")
                    print(f"[executor] Petoi {step['phase']} at planner node {step['cap']}")
                    if self.petoi:
                        held_cap = self.petoi.move_cap(step, held_cap, False)
                    else:
                        held_cap = self.petoi_action_dry_run(step)
                    if self.live:
                        self._wait_until(lambda actual: self._matches(actual, expected),
                                         "Petoi cap move to match planner state",
                                         timeout=self.cfg["petoi"]["pick_duration_s"]
                                         + self.cfg["petoi"]["place_duration_s"] + 15)
                else:
                    next_step = solution["steps"][index + 1] if index + 1 < len(solution["steps"]) else None
                    if self.live and next_step and next_step.get("type") == "petoi" \
                            and next_step.get("phase") == "place":
                        self.petoi.preposition_for_goal(int(next_step["cap"]))
                    elif not self.live and next_step and next_step.get("type") == "petoi" \
                            and next_step.get("phase") == "place":
                        print(f"[dry-run] Petoi may preposition outside before final Pocketbot step "
                              f"to goal node {next_step['cap']}.")
                    self._execute_car_step(token, before, expected)
            print("[executor] solution sequence complete")
        except Exception:
            if self.live and self.pocketbot:
                self.pocketbot.send([PocketbotLink.STAY] * len(solution["states"][0]["robots"]))
            if self.petoi:
                self.petoi.robot.stop()
            raise

    @staticmethod
    def petoi_action_dry_run(step):
        print(f"[dry-run] would send Petoi {step['phase']} skill")
        return int(step["cap"]) if step["phase"] == "lift" else None
