import os
import json
import math
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np


class PocketBotGridSim:
    def __init__(self, root):
        self.root = root
        self.root.title("PocketBot 2D Grid & Line-Following Simulator")

        self.script_dir = os.path.dirname(os.path.abspath(__file__))
        self.running = False
        self.dt = 0.005  # 200 Hz control loop (5 ms)
        self.sim_time = 0.0
        self.trail = []

        # Default parameters (all editable in UI & saved/loaded via JSON)
        self.params = {
            # Grid geometry (mm)
            "max_col": 4,
            "max_row": 4,
            "edge_len": 220.0,
            "line_width": 20.0,
            "gap_dist": 52.0,
            "gap_width": 22.0,

            # Robot physical dimensions (mm)
            "body_len": 46.0,
            "body_width": 39.0,
            "axle1_from_back": 7.0,
            "axle2_from_back": 23.0,
            "wheel_diam": 15.0,
            "sensor_from_front": 2.0,
            "sensor_side_offset": 12.0,
            "driven_config": "FR_RL",   # Diagonal driven: Front-Right & Rear-Left
            "max_motor_rpm": 260.0,
            "deadband": 10.0,
            "mismatch": 0.96,

            # Initial pose & sequence
            "init_x": 0,
            "init_y": 0,
            "init_dir": 1,              # 0:E (+X), 1:N (+Y), 2:W (-X), 3:S (-Y)
            "sequence": "1, 3, 1, 2, 4, 0",

            # PD gains, speeds, and delays
            "p_fwd": 0.60,
            "d_fwd": 0.90,
            "p_rev": 0.35,
            "d_rev": 0.50,
            "max_speed": 45.0,
            "rev_speed": 35.0,
            "turn_speed": 25.0,
            "blind_turn_ms": 220.0,
            "nudge_ms": 140.0,
            "turn_settle_ms": 80.0,
        }

        self.entries = {}
        self._build_ui()
        self.reset_sim()

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------
    def _build_ui(self):
        main_frame = ttk.Frame(self.root, padding=8)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # Left Simulation Canvas
        self.canvas_size = 660
        self.canvas = tk.Canvas(
            main_frame, width=self.canvas_size, height=self.canvas_size, bg="#f4f4f4"
        )
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Right Scrollable Panel
        right_outer = ttk.Frame(main_frame, width=390)
        right_outer.pack(side=tk.RIGHT, fill=tk.Y, padx=(8, 0))

        ctrl_canvas = tk.Canvas(right_outer, width=370)
        scrollbar = ttk.Scrollbar(right_outer, orient="vertical", command=ctrl_canvas.yview)
        self.ctrl_frame = ttk.Frame(ctrl_canvas)

        self.ctrl_frame.bind(
            "<Configure>",
            lambda e: ctrl_canvas.configure(scrollregion=ctrl_canvas.bbox("all")),
        )
        ctrl_canvas.create_window((0, 0), window=self.ctrl_frame, anchor="nw")
        ctrl_canvas.configure(yscrollcommand=scrollbar.set)

        ctrl_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Mousewheel scrolling
        ctrl_canvas.bind_all(
            "<MouseWheel>",
            lambda e: ctrl_canvas.yview_scroll(int(-1 * (e.delta / 120)), "units"),
        )

        # Top Control & JSON Buttons
        btn_row1 = ttk.Frame(self.ctrl_frame)
        btn_row1.pack(fill=tk.X, pady=(0, 4))
        ttk.Button(btn_row1, text="Start / Pause", command=self.toggle_run).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2
        )
        ttk.Button(btn_row1, text="Apply & Reset", command=self.reset_sim).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2
        )

        btn_row2 = ttk.Frame(self.ctrl_frame)
        btn_row2.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(btn_row2, text="Load JSON", command=self.load_json).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2
        )
        ttk.Button(btn_row2, text="Save JSON", command=self.save_json).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2
        )

        # Status Bar
        self.status_var = tk.StringVar(value="Ready")
        ttk.Label(
            self.ctrl_frame, textvariable=self.status_var, foreground="#0055aa", wraplength=350
        ).pack(fill=tk.X, pady=4)

        # Helper to build grouped typebox sections
        def add_group(title, fields):
            box = ttk.LabelFrame(self.ctrl_frame, text=title, padding=6)
            box.pack(fill=tk.X, pady=4)
            for key, label in fields:
                row = ttk.Frame(box)
                row.pack(fill=tk.X, pady=1)
                ttk.Label(row, text=label, width=25).pack(side=tk.LEFT)
                ent = ttk.Entry(row, width=15)
                ent.insert(0, str(self.params[key]))
                ent.pack(side=tk.RIGHT)
                self.entries[key] = ent

        add_group("Initial Pose & Sequence", [
            ("init_x", "Init X (0..MAX_COL)"),
            ("init_y", "Init Y (0..MAX_ROW)"),
            ("init_dir", "Init Dir (0:E,1:N,2:W,3:S)"),
            ("sequence", "Sequence IDs"),
        ])

        add_group("PD Gains, Speeds & Delays", [
            ("p_fwd", "P_GAIN_FWD"),
            ("d_fwd", "D_GAIN_FWD"),
            ("p_rev", "P_GAIN_REV"),
            ("d_rev", "D_GAIN_REV"),
            ("max_speed", "MAX_SPEED (PWM)"),
            ("rev_speed", "REV_MAX_SPEED (PWM)"),
            ("turn_speed", "TURN_SPEED (PWM)"),
            ("blind_turn_ms", "BLIND_TURN_MS (ms)"),
            ("nudge_ms", "BOUNDARY_NUDGE_MS (ms)"),
            ("turn_settle_ms", "TURN_SETTLE_MS (ms)"),
        ])

        add_group("Robot Dimensions & Drive Config", [
            ("body_len", "Body Length (mm)"),
            ("body_width", "Body Width (mm)"),
            ("axle1_from_back", "Axle 1 from Back (mm)"),
            ("axle2_from_back", "Axle 2 from Back (mm)"),
            ("wheel_diam", "Wheel Diameter (mm)"),
            ("sensor_from_front", "Center Sensor from Front"),
            ("sensor_side_offset", "Side Sensor Offset (mm)"),
            ("driven_config", "Driven Wheels (FR_RL/FL_RR)"),
            ("max_motor_rpm", "Max Motor RPM (@100 PWM)"),
            ("deadband", "Motor Deadband (PWM)"),
            ("mismatch", "Motor Mismatch (R/L)"),
        ])

        add_group("Grid Geometry (mm)", [
            ("max_col", "MAX_COL"),
            ("max_row", "MAX_ROW"),
            ("edge_len", "Node Edge Length (mm)"),
            ("line_width", "Edge Thickness (mm)"),
            ("gap_dist", "Whitespace Dist from Node"),
            ("gap_width", "Whitespace Width (mm)"),
        ])

    # ------------------------------------------------------------------
    # JSON Save / Load & Entry Parsing
    # ------------------------------------------------------------------
    def _read_entries(self):
        int_keys = {"max_col", "max_row", "init_x", "init_y", "init_dir"}
        str_keys = {"sequence", "driven_config"}
        for k, ent in self.entries.items():
            raw = ent.get().strip()
            if k in int_keys:
                self.params[k] = int(float(raw))
            elif k in str_keys:
                self.params[k] = raw
            else:
                self.params[k] = float(raw)

    def _populate_entries(self):
        for k, ent in self.entries.items():
            if k in self.params:
                ent.delete(0, tk.END)
                ent.insert(0, str(self.params[k]))

    def save_json(self):
        try:
            self._read_entries()
        except ValueError as e:
            messagebox.showerror("Invalid Input", f"Check numeric fields before saving:\n{e}")
            return

        path = filedialog.asksaveasfilename(
            initialdir=self.script_dir,
            initialfile="pocketbot_sim_config.json",
            defaultextension=".json",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")],
        )
        if not path:
            return
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.params, f, indent=2)
        self.status_var.set(f"Saved config to {os.path.basename(path)}")

    def load_json(self):
        path = filedialog.askopenfilename(
            initialdir=self.script_dir,
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                loaded = json.load(f)
            self.params.update(loaded)
            self._populate_entries()
            self.reset_sim()
            self.status_var.set(f"Loaded config from {os.path.basename(path)}")
        except Exception as e:
            messagebox.showerror("Load Error", f"Failed to load JSON:\n{e}")

    # ------------------------------------------------------------------
    # Geometry Helpers & Simulation Reset
    # ------------------------------------------------------------------
    def _kinematic_offsets(self):
        """
        Effective kinematic center sits halfway between Axle 1 and Axle 2.
        Returns (center_from_back, sensor_ahead_of_center, effective_track_width).
        """
        center_from_back = 0.5 * (
            self.params["axle1_from_back"] + self.params["axle2_from_back"]
        )
        sensor_ahead = (
            self.params["body_len"]
            - center_from_back
            - self.params["sensor_from_front"]
        )
        axle_span = abs(self.params["axle2_from_back"] - self.params["axle1_from_back"])
        track_w = math.hypot(self.params["body_width"], axle_span)
        return center_from_back, sensor_ahead, track_w

    def reset_sim(self):
        self.running = False
        try:
            self._read_entries()
        except ValueError as e:
            messagebox.showerror("Invalid Input", f"Check numeric fields:\n{e}")
            return

        try:
            self.seq = [
                int(x.strip())
                for x in self.params["sequence"].split(",")
                if x.strip() != ""
            ]
        except ValueError:
            self.seq = [0]

        self.cur_x = max(0, min(self.params["max_col"], self.params["init_x"]))
        self.cur_y = max(0, min(self.params["max_row"], self.params["init_y"]))
        self.cur_dir = self.params["init_dir"] % 4

        # Place effective kinematic center on (cur_x, cur_y)
        self.x = self.cur_x * self.params["edge_len"]
        self.y = self.cur_y * self.params["edge_len"]
        self.theta = self.cur_dir * (math.pi / 2.0)

        self.seq_idx = 0
        self.substate = "INIT_CMD"
        self.state_timer = 0.0
        self.gap_counter = 0
        self.last_error = 0.0
        self.last_line_pos = 100.0
        self.pwm_left = 0.0
        self.pwm_right = 0.0
        self.trail = [(self.x, self.y)]
        self.sim_time = 0.0

        self.read_sensors(add_noise=False)
        self.status_var.set(f"Ready at ({self.cur_x}, {self.cur_y}) dir={self.cur_dir}")
        self.draw()

    def toggle_run(self):
        self.running = not self.running
        if self.running:
            self._loop()

    # ------------------------------------------------------------------
    # Virtual Map & Sensor Sampling
    # ------------------------------------------------------------------
    def sample_point(self, px, py):
        L = self.params["edge_len"]
        half_w = self.params["line_width"] / 2.0
        max_x = self.params["max_col"] * L
        max_y = self.params["max_row"] * L

        if px < -half_w or px > max_x + half_w or py < -half_w or py > max_y + half_w:
            return 0.0

        gx = round(px / L) * L
        gy = round(py / L) * L
        dx = abs(px - gx)
        dy = abs(py - gy)

        on_vert = dx <= half_w and (-half_w <= py <= max_y + half_w)
        on_horiz = dy <= half_w and (-half_w <= px <= max_x + half_w)

        if not (on_vert or on_horiz):
            return 0.0

        g_start = self.params["gap_dist"]
        g_end = g_start + self.params["gap_width"]

        if on_horiz and (g_start <= dx <= g_end) and dy <= half_w:
            return 0.0
        if on_vert and (g_start <= dy <= g_end) and dx <= half_w:
            return 0.0

        return 100.0

    def read_sensors(self, add_noise=True):
        _, sensor_ahead, _ = self._kinematic_offsets()
        cos_t = math.cos(self.theta)
        sin_t = math.sin(self.theta)

        fx = self.x + sensor_ahead * cos_t
        fy = self.y + sensor_ahead * sin_t

        lat_offset = self.params["sensor_side_offset"]
        vals = []
        for lat in [lat_offset, 0.0, -lat_offset]:  # Left (+lat), Center (0), Right (-lat)
            sx = fx - lat * sin_t
            sy = fy + lat * cos_t
            noise = np.random.normal(0.0, 1.5) if add_noise else 0.0
            v = float(np.clip(self.sample_point(sx, sy) + noise, 0.0, 100.0))
            vals.append(v)
        self.sensors = vals
        return vals

    # ------------------------------------------------------------------
    # State-Machine & PD Controller (Matches C Firmware)
    # ------------------------------------------------------------------
    def has_branch(self, x, y, d):
        if d == 0 and x >= self.params["max_col"]:
            return False
        if d == 2 and x <= 0:
            return False
        if d == 1 and y >= self.params["max_row"]:
            return False
        if d == 3 and y <= 0:
            return False
        return True

    def is_white_gap(self):
        return all(s < 45.0 for s in self.sensors)

    def is_white_debounced(self):
        if self.is_white_gap():
            self.gap_counter += 1
        else:
            self.gap_counter = 0
        return self.gap_counter >= 3

    def is_cross_bar(self):
        return self.sensors[0] >= 45.0 or self.sensors[2] >= 45.0

    def is_center_line(self):
        return self.sensors[1] >= 45.0

    def follow_pd(self, dir_sign, speed_limit):
        s = self.sensors
        line_sum = sum(s)
        line_on = any(v >= 45.0 for v in s)

        if line_sum > 0 and line_on:
            line_pos = (s[0] * 0.0 + s[1] * 100.0 + s[2] * 200.0) / line_sum
            self.last_line_pos = line_pos
        else:
            self.pwm_left = dir_sign * speed_limit
            self.pwm_right = dir_sign * speed_limit
            return

        error = line_pos - 100.0
        deriv = error - self.last_error
        self.last_error = error

        p_gain = self.params["p_fwd"] if dir_sign >= 0 else self.params["p_rev"]
        d_gain = self.params["d_fwd"] if dir_sign >= 0 else self.params["d_rev"]
        steer_sign = -1.0 if dir_sign < 0 else 1.0

        diff = steer_sign * (error * p_gain + deriv * d_gain)
        if dir_sign == 0:
            self.pwm_left = float(np.clip(diff, -speed_limit, speed_limit))
            self.pwm_right = float(np.clip(-diff, -speed_limit, speed_limit))
        else:
            base = speed_limit - abs(diff)
            self.pwm_left = float(np.clip(dir_sign * base + diff, -speed_limit, speed_limit))
            self.pwm_right = float(np.clip(dir_sign * base - diff, -speed_limit, speed_limit))

    def step_controller(self):
        self.read_sensors(add_noise=True)

        if self.seq_idx >= len(self.seq):
            self.pwm_left = 0.0
            self.pwm_right = 0.0
            self.running = False
            self.status_var.set(f"Finished at ({self.cur_x}, {self.cur_y}) dir={self.cur_dir}")
            return

        cmd = self.seq[self.seq_idx]
        spd = self.params["max_speed"]
        rev_spd = self.params["rev_speed"]
        turn_spd = self.params["turn_speed"]

        if self.substate == "INIT_CMD":
            self.last_error = 0.0
            self.gap_counter = 0
            self.state_timer = 0.0
            if cmd == 0:
                self.substate = "STAY"
            elif cmd in (1, 5, 6):
                self.substate = "PS2_CROSS_BAR" if cmd == 6 else "FWD_LEAVE_1"
            elif cmd in (2, 3):
                self.substate = "TURN_BLIND"
            elif cmd in (4, 7):
                self.substate = "REV_LEAVE_5" if cmd == 7 else "REV_CROSS_BAR"
            else:
                self._finish_cmd()

        elif self.substate == "STAY":
            self.pwm_left = self.pwm_right = 0.0
            self.state_timer += self.dt
            if self.state_timer >= 1.0:
                self._finish_cmd()

        # --- FORWARD / PUSH STATES ---
        elif self.substate == "PS2_CROSS_BAR":
            self.follow_pd(1, spd)
            if self.is_cross_bar():
                self.substate = "PS2_EXIT_BAR"
        elif self.substate == "PS2_EXIT_BAR":
            self.pwm_left = self.pwm_right = spd
            if not self.is_cross_bar():
                self.substate = "FWD_LEAVE_1"
        elif self.substate == "FWD_LEAVE_1":
            self.follow_pd(1, spd)
            if self.is_white_debounced():
                self.substate = "FWD_GAP_2"
        elif self.substate == "FWD_GAP_2":
            self.pwm_left = self.pwm_right = spd
            if self.is_center_line():
                self.gap_counter = 0
                self.substate = "FWD_EDGE_3"
        elif self.substate == "FWD_EDGE_3":
            self.follow_pd(1, spd)
            if self.is_white_debounced():
                self.substate = "FWD_GAP_4"
        elif self.substate == "FWD_GAP_4":
            self.pwm_left = self.pwm_right = spd
            if self.is_center_line():
                if cmd in (5, 6):
                    self._step_coords(1)
                    self._finish_cmd()
                else:
                    self.substate = "FWD_ENTRY_5"
        elif self.substate == "FWD_ENTRY_5":
            self.follow_pd(1, spd)
            if self.is_cross_bar():
                self.substate = "FWD_BAR_6"
        elif self.substate == "FWD_BAR_6":
            self.pwm_left = self.pwm_right = spd
            if not self.is_cross_bar():
                self._step_coords(1)
                if self.has_branch(self.cur_x, self.cur_y, self.cur_dir):
                    self.substate = "FWD_CENTER_7"
                else:
                    self.state_timer = 0.0
                    self.substate = "FWD_NUDGE_7"
        elif self.substate == "FWD_CENTER_7":
            self.pwm_left = self.pwm_right = spd
            if self.is_center_line():
                self._finish_cmd()
        elif self.substate == "FWD_NUDGE_7":
            self.pwm_left = self.pwm_right = spd
            self.state_timer += self.dt
            if self.state_timer >= (self.params["nudge_ms"] / 1000.0):
                self._finish_cmd()

        # --- REVERSE STATES ---
        elif self.substate == "REV_CROSS_BAR":
            self.pwm_left = self.pwm_right = -rev_spd
            if self.is_cross_bar():
                self.substate = "REV_EXIT_BAR"
        elif self.substate == "REV_EXIT_BAR":
            self.pwm_left = self.pwm_right = -rev_spd
            if not self.is_cross_bar():
                self.gap_counter = 0
                self.substate = "REV_LEAVE_5"
        elif self.substate == "REV_LEAVE_5":
            self.follow_pd(-1, rev_spd)
            if self.is_white_debounced():
                self.substate = "REV_GAP_4"
        elif self.substate == "REV_GAP_4":
            self.pwm_left = self.pwm_right = -rev_spd
            if self.is_center_line():
                self.gap_counter = 0
                self.substate = "REV_EDGE_3"
        elif self.substate == "REV_EDGE_3":
            self.follow_pd(-1, rev_spd)
            if self.is_white_debounced():
                self.substate = "REV_GAP_2"
        elif self.substate == "REV_GAP_2":
            self.pwm_left = self.pwm_right = -rev_spd
            if self.is_center_line():
                self._step_coords(-1)
                self._finish_cmd()

        # --- TURN STATES ---
        elif self.substate == "TURN_BLIND":
            t_dir = 1.0 if cmd == 2 else -1.0  # +1 CCW, -1 CW
            self.pwm_left = -t_dir * turn_spd
            self.pwm_right = t_dir * turn_spd
            self.state_timer += self.dt
            if self.state_timer >= (self.params["blind_turn_ms"] / 1000.0):
                target_dir = (self.cur_dir + (1 if cmd == 2 else 3)) % 4
                if self.has_branch(self.cur_x, self.cur_y, target_dir):
                    self.substate = "TURN_CATCH"
                else:
                    self.state_timer = 0.0
                    self.substate = "TURN_EXTRA_BLIND"
        elif self.substate == "TURN_CATCH":
            t_dir = 1.0 if cmd == 2 else -1.0
            self.pwm_left = -t_dir * turn_spd
            self.pwm_right = t_dir * turn_spd
            if self.is_center_line():
                self.cur_dir = (self.cur_dir + (1 if cmd == 2 else 3)) % 4
                self.state_timer = 0.0
                self.substate = "TURN_SETTLE"
        elif self.substate == "TURN_EXTRA_BLIND":
            t_dir = 1.0 if cmd == 2 else -1.0
            self.pwm_left = -t_dir * turn_spd
            self.pwm_right = t_dir * turn_spd
            self.state_timer += self.dt
            if self.state_timer >= (self.params["blind_turn_ms"] * 0.25 / 1000.0):
                self.cur_dir = (self.cur_dir + (1 if cmd == 2 else 3)) % 4
                self._finish_cmd()
        elif self.substate == "TURN_SETTLE":
            self.follow_pd(0, 15.0)
            self.state_timer += self.dt
            if self.state_timer >= (self.params["turn_settle_ms"] / 1000.0):
                self._finish_cmd()

        self.status_var.set(
            f"Step {self.seq_idx}/{len(self.seq)} (cmd={cmd}) | {self.substate} | "
            f"Grid=({self.cur_x},{self.cur_y}) dir={self.cur_dir}"
        )

    def _step_coords(self, sign):
        dx = 1 if self.cur_dir == 0 else (-1 if self.cur_dir == 2 else 0)
        dy = 1 if self.cur_dir == 1 else (-1 if self.cur_dir == 3 else 0)
        self.cur_x = max(0, min(self.params["max_col"], self.cur_x + sign * dx))
        self.cur_y = max(0, min(self.params["max_row"], self.cur_y + sign * dy))

    def _finish_cmd(self):
        self.pwm_left = 0.0
        self.pwm_right = 0.0
        self.seq_idx += 1
        self.substate = "INIT_CMD"

    # ------------------------------------------------------------------
    # Differential-Drive Kinematics (Wheel Diameter & RPM)
    # ------------------------------------------------------------------
    def step_physics(self):
        _, _, track_w = self._kinematic_offsets()
        max_lin_vel = (math.pi * self.params["wheel_diam"] * self.params["max_motor_rpm"]) / 60.0
        db = self.params["deadband"]

        def pwm_to_vel(pwm, scale=1.0):
            if abs(pwm) < db:
                return 0.0
            eff = (abs(pwm) - db) / max(1.0, (100.0 - db))
            return math.copysign(eff * max_lin_vel * scale, pwm)

        v_l = pwm_to_vel(self.pwm_left, 1.0)
        v_r = pwm_to_vel(self.pwm_right, self.params["mismatch"])

        v = 0.5 * (v_l + v_r)
        omega = (v_r - v_l) / max(1.0, track_w)

        self.x += v * math.cos(self.theta) * self.dt
        self.y += v * math.sin(self.theta) * self.dt
        self.theta = (self.theta + omega * self.dt) % (2.0 * math.pi)
        self.sim_time += self.dt

        if len(self.trail) == 0 or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 3.0:
            self.trail.append((self.x, self.y))

    # ------------------------------------------------------------------
    # Rendering (Complete Grid Corners, 46x39mm Chassis, Wheels, Sensors)
    # ------------------------------------------------------------------
    def draw(self):
        self.canvas.delete("all")
        margin = 65.0
        max_dim = max(self.params["max_col"], self.params["max_row"], 1) * self.params["edge_len"]
        scale = (self.canvas_size - 2 * margin) / max_dim

        def to_px(wx, wy):
            return margin + wx * scale, self.canvas_size - (margin + wy * scale)

        L = self.params["edge_len"]
        lw = self.params["line_width"]
        lw_px = max(2, lw * scale)
        half_lw = lw / 2.0

        # 1. Draw vertical and horizontal grid edges
        for c in range(self.params["max_col"] + 1):
            x0, y0 = to_px(c * L, 0)
            x1, y1 = to_px(c * L, self.params["max_row"] * L)
            self.canvas.create_line(x0, y0, x1, y1, fill="#222222", width=lw_px)

        for r in range(self.params["max_row"] + 1):
            x0, y0 = to_px(0, r * L)
            x1, y1 = to_px(self.params["max_col"] * L, r * L)
            self.canvas.create_line(x0, y0, x1, y1, fill="#222222", width=lw_px)

        # 2. Draw thickness x thickness black squares at every node so outer corners are complete
        for c in range(self.params["max_col"] + 1):
            for r in range(self.params["max_row"] + 1):
                nx, ny = c * L, r * L
                sx0, sy0 = to_px(nx - half_lw, ny + half_lw)
                sx1, sy1 = to_px(nx + half_lw, ny - half_lw)
                self.canvas.create_rectangle(sx0, sy0, sx1, sy1, fill="#222222", outline="")

        # 3. Draw white gaps around every node
        g_start = self.params["gap_dist"]
        g_end = g_start + self.params["gap_width"]
        for c in range(self.params["max_col"] + 1):
            for r in range(self.params["max_row"] + 1):
                nx, ny = c * L, r * L
                for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                    gx0, gy0 = to_px(nx + dx * g_start, ny + dy * g_start)
                    gx1, gy1 = to_px(nx + dx * g_end, ny + dy * g_end)
                    self.canvas.create_line(gx0, gy0, gx1, gy1, fill="#f4f4f4", width=lw_px + 2)

        # 4. Draw robot path trail
        if len(self.trail) > 1:
            pts = [coord for p in self.trail for coord in to_px(p[0], p[1])]
            self.canvas.create_line(*pts, fill="#3b82f6", width=2)

        # 5. Draw rectangular chassis (46mm x 39mm) around effective kinematic center
        center_from_back, sensor_ahead, _ = self._kinematic_offsets()
        front_dist = self.params["body_len"] - center_from_back
        back_dist = -center_from_back
        half_w = self.params["body_width"] / 2.0

        cos_t = math.cos(self.theta)
        sin_t = math.sin(self.theta)

        def local_to_world(lx, ly):
            return (
                self.x + lx * cos_t - ly * sin_t,
                self.y + lx * sin_t + ly * cos_t,
            )

        corners_local = [
            (front_dist, half_w),
            (front_dist, -half_w),
            (back_dist, -half_w),
            (back_dist, half_w),
        ]
        poly_pts = [c for lx, ly in corners_local for c in to_px(*local_to_world(lx, ly))]
        self.canvas.create_polygon(*poly_pts, fill="#dbeafe", outline="#1d4ed8", width=2)

        # Front bumper highlight line
        f0 = to_px(*local_to_world(front_dist, half_w))
        f1 = to_px(*local_to_world(front_dist, -half_w))
        self.canvas.create_line(*f0, *f1, fill="#ef4444", width=3)

        # 6. Draw 4 wheels (highlight driven diagonal pair in dark blue, passive in gray)
        ax1_x = self.params["axle1_from_back"] - center_from_back
        ax2_x = self.params["axle2_from_back"] - center_from_back
        w_half_len = self.params["wheel_diam"] / 2.0
        w_lat = half_w + 1.5
        driven = self.params["driven_config"].upper()

        wheels = [
            ("RL", ax1_x, w_lat, driven == "FR_RL"),
            ("RR", ax1_x, -w_lat, driven == "FL_RR"),
            ("FL", ax2_x, w_lat, driven == "FL_RR"),
            ("FR", ax2_x, -w_lat, driven == "FR_RL"),
        ]
        for _, wx, wy, is_driven in wheels:
            p0 = to_px(*local_to_world(wx - w_half_len, wy))
            p1 = to_px(*local_to_world(wx + w_half_len, wy))
            self.canvas.create_line(
                *p0, *p1,
                fill="#1e3a8a" if is_driven else "#9ca3af",
                width=max(3, int(3.5 * scale)),
            )

        # 7. Draw 3 front sensors (green = on line >= 45, gray = off)
        lat_off = self.params["sensor_side_offset"]
        for idx, lat in enumerate([lat_off, 0.0, -lat_off]):
            sx, sy = to_px(*local_to_world(sensor_ahead, lat))
            color = "#22c55e" if self.sensors[idx] >= 45.0 else "#9ca3af"
            self.canvas.create_oval(sx - 4, sy - 4, sx + 4, sy + 4, fill=color, outline="#111111")

    def _loop(self):
        if not self.running:
            return
        for _ in range(4):
            if self.running:
                self.step_controller()
                self.step_physics()
        self.draw()
        self.root.after(20, self._loop)


if __name__ == "__main__":
    root = tk.Tk()
    app = PocketBotGridSim(root)
    root.mainloop()
