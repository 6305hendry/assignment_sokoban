import tkinter as tk
from tkinter import ttk
import numpy as np
import math

class PocketBotGridSim:
    def __init__(self, root):
        self.root = root
        self.root.title("PocketBot 2D Grid & Line-Following Simulator")

        # Simulation state
        self.running = False
        self.dt = 0.005  # 200 Hz control loop (5 ms)
        self.sim_time = 0.0
        self.trail = []

        # Default parameters
        self.params = {
            # Grid parameters (mm)
            "max_col": 4,
            "max_row": 4,
            "edge_len": 300.0,
            "line_width": 18.0,
            "gap_dist": 45.0,     # distance from node center to start of white gap
            "gap_width": 20.0,    # width of white gap
            # Robot initial pose & sequence
            "init_x": 0,
            "init_y": 0,
            "init_dir": 1,        # 0:E (+X), 1:N (+Y), 2:W (-X), 3:S (-Y)
            "sequence": "1, 3, 1, 2, 4, 0",
            # Physical & control parameters
            "mismatch": 0.96,     # right motor scale relative to left (1.0 = identical)
            "p_fwd": 0.60,
            "d_fwd": 0.90,
            "p_rev": 0.35,
            "d_rev": 0.50,
            "max_speed": 45.0,
            "rev_speed": 35.0,
            "turn_speed": 25.0,
            "blind_turn_ms": 220.0,
            "nudge_ms": 140.0,
        }

        # Physical chassis constants (mm)
        self.wheel_base = 85.0
        self.sensor_offset = 42.0   # front sensors ahead of wheel axle
        self.sensor_spacing = 14.0  # lateral distance between left/center/right sensors
        self.max_wheel_vel = 350.0  # mm/s at PWM = 100
        self.deadband = 10.0        # motor PWM deadband

        self._build_ui()
        self.reset_sim()

    def _build_ui(self):
        main_frame = ttk.Frame(self.root, padding=8)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # Left Canvas
        self.canvas_size = 640
        self.canvas = tk.Canvas(main_frame, width=self.canvas_size, height=self.canvas_size, bg="#f4f4f4")
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Right Control Panel (Scrollable)
        right_outer = ttk.Frame(main_frame, width=360)
        right_outer.pack(side=tk.RIGHT, fill=tk.Y, padx=(8, 0))

        ctrl_canvas = tk.Canvas(right_outer, width=340)
        scrollbar = ttk.Scrollbar(right_outer, orient="vertical", command=ctrl_canvas.yview)
        self.ctrl_frame = ttk.Frame(ctrl_canvas)

        self.ctrl_frame.bind(
            "<Configure>",
            lambda e: ctrl_canvas.configure(scrollregion=ctrl_canvas.bbox("all"))
        )
        ctrl_canvas.create_window((0, 0), window=self.ctrl_frame, anchor="nw")
        ctrl_canvas.configure(yscrollcommand=scrollbar.set)

        ctrl_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Action Buttons
        btn_frame = ttk.Frame(self.ctrl_frame)
        btn_frame.pack(fill=tk.X, pady=(0, 6))
        self.btn_start = ttk.Button(btn_frame, text="Start / Pause", command=self.toggle_run)
        self.btn_start.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(btn_frame, text="Reset", command=self.reset_sim).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        # Status Readout
        self.status_var = tk.StringVar(value="Ready")
        ttk.Label(self.ctrl_frame, textvariable=self.status_var, foreground="#0055aa", wraplength=320).pack(fill=tk.X, pady=4)

        # Sliders for real-time tuning
        slider_box = ttk.LabelFrame(self.ctrl_frame, text="Live Sliders (Tune Any Time)", padding=6)
        slider_box.pack(fill=tk.X, pady=4)

        self.sliders = {}
        slider_defs = [
            ("p_fwd", "P Gain (Fwd)", 0.0, 2.0, 0.05),
            ("d_fwd", "D Gain (Fwd)", 0.0, 3.0, 0.05),
            ("p_rev", "P Gain (Rev)", 0.0, 1.5, 0.05),
            ("d_rev", "D Gain (Rev)", 0.0, 2.0, 0.05),
            ("max_speed", "MAX_SPEED", 15.0, 100.0, 1.0),
            ("rev_speed", "REV_MAX_SPEED", 15.0, 80.0, 1.0),
            ("turn_speed", "TURN_SPEED", 15.0, 60.0, 1.0),
            ("blind_turn_ms", "BLIND_TURN_MS", 50.0, 500.0, 5.0),
            ("nudge_ms", "BOUNDARY_NUDGE_MS", 0.0, 400.0, 10.0),
            ("mismatch", "Motor Mismatch (R/L)", 0.80, 1.20, 0.01),
        ]

        for key, label, vmin, vmax, res in slider_defs:
            row = ttk.Frame(slider_box)
            row.pack(fill=tk.X, pady=1)
            val_lbl = ttk.Label(row, text=f"{self.params[key]:.2f}", width=6)
            ttk.Label(row, text=label, width=20).pack(side=tk.LEFT)
            val_lbl.pack(side=tk.RIGHT)
            scale = tk.Scale(
                row, from_=vmin, to=vmax, resolution=res, orient=tk.HORIZONTAL,
                showvalue=False, length=120,
                command=lambda v, k=key, l=val_lbl: self._on_slider(k, v, l)
            )
            scale.set(self.params[key])
            scale.pack(side=tk.RIGHT, padx=4)
            self.sliders[key] = scale

        # Typeboxes for Grid & Initial Pose
        entry_box = ttk.LabelFrame(self.ctrl_frame, text="Grid & Initial Pose (Click Reset to Apply)", padding=6)
        entry_box.pack(fill=tk.X, pady=4)

        self.entries = {}
        entry_defs = [
            ("max_col", "MAX_COL"),
            ("max_row", "MAX_ROW"),
            ("edge_len", "Node Edge Length (mm)"),
            ("line_width", "Edge Thickness (mm)"),
            ("gap_dist", "Gap Dist from Node (mm)"),
            ("gap_width", "Whitespace Width (mm)"),
            ("init_x", "Init X (0..MAX_COL)"),
            ("init_y", "Init Y (0..MAX_ROW)"),
            ("init_dir", "Init Dir (0:E,1:N,2:W,3:S)"),
            ("sequence", "Sequence IDs"),
        ]

        for key, label in entry_defs:
            row = ttk.Frame(entry_box)
            row.pack(fill=tk.X, pady=2)
            ttk.Label(row, text=label, width=22).pack(side=tk.LEFT)
            ent = ttk.Entry(row, width=16)
            ent.insert(0, str(self.params[key]))
            ent.pack(side=tk.RIGHT)
            self.entries[key] = ent

    def _on_slider(self, key, val, lbl):
        fval = float(val)
        self.params[key] = fval
        lbl.config(text=f"{fval:.2f}")

    def _read_entries(self):
        int_keys = {"max_col", "max_row", "init_x", "init_y", "init_dir"}
        float_keys = {"edge_len", "line_width", "gap_dist", "gap_width"}
        for k, ent in self.entries.items():
            raw = ent.get().strip()
            if k in int_keys:
                self.params[k] = int(raw)
            elif k in float_keys:
                self.params[k] = float(raw)
            else:
                self.params[k] = raw

    def reset_sim(self):
        self.running = False
        self._read_entries()

        # Parse sequence
        try:
            self.seq = [int(x.strip()) for x in self.params["sequence"].split(",") if x.strip() != ""]
        except ValueError:
            self.seq = [0]

        # Logical grid pose
        self.cur_x = max(0, min(self.params["max_col"], self.params["init_x"]))
        self.cur_y = max(0, min(self.params["max_row"], self.params["init_y"]))
        self.cur_dir = self.params["init_dir"] % 4

        # Physical continuous pose (mm, rad)
        # Axle starts centered on (cur_x, cur_y) so front sensors rest on forward stub (State 1)
        self.x = self.cur_x * self.params["edge_len"]
        self.y = self.cur_y * self.params["edge_len"]
        self.theta = self.cur_dir * (math.pi / 2.0)

        # Controller & state-machine memory
        self.seq_idx = 0
        self.substate = "INIT_CMD"
        self.state_timer = 0.0
        self.gap_counter = 0
        self.last_error = 0.0
        self.last_line_pos = 100.0
        self.pwm_left = 0.0
        self.pwm_right = 0.0
        self.sensors = [0.0, 100.0, 0.0]
        self.trail = [(self.x, self.y)]
        self.sim_time = 0.0

        self.status_var.set(f"Reset at ({self.cur_x}, {self.cur_y}) dir={self.cur_dir}")
        self.draw()

    def toggle_run(self):
        self.running = not self.running
        if self.running:
            self._loop()

    # --- Virtual Map Sampling ---
    def sample_point(self, px, py):
        """Returns 100.0 if (px, py) is on black tape, 0.0 if on white background or gap."""
        L = self.params["edge_len"]
        half_w = self.params["line_width"] / 2.0
        max_x = self.params["max_col"] * L
        max_y = self.params["max_row"] * L

        if px < -half_w or px > max_x + half_w or py < -half_w or py > max_y + half_w:
            return 0.0

        # Nearest grid column and row lines
        gx = round(px / L) * L
        gy = round(py / L) * L
        dx = abs(px - gx)
        dy = abs(py - gy)

        on_vert = dx <= half_w and (-half_w <= py <= max_y + half_w)
        on_horiz = dy <= half_w and (-half_w <= px <= max_x + half_w)

        if not (on_vert or on_horiz):
            return 0.0

        # Check white gaps surrounding every node (gx, gy)
        g_start = self.params["gap_dist"]
        g_end = g_start + self.params["gap_width"]

        # Gap along horizontal branch near node (gx, gy)
        if on_horiz and (g_start <= dx <= g_end) and dy <= half_w:
            return 0.0
        # Gap along vertical branch near node (gx, gy)
        if on_vert and (g_start <= dy <= g_end) and dx <= half_w:
            return 0.0

        return 100.0

    def read_sensors(self):
        cos_t = math.cos(self.theta)
        sin_t = math.sin(self.theta)
        # Forward center point of sensor bar
        fx = self.x + self.sensor_offset * cos_t
        fy = self.y + self.sensor_offset * sin_t
        # Left (-lateral), Center (0), Right (+lateral) relative to robot heading
        offsets = [self.sensor_spacing, 0.0, -self.sensor_spacing]
        vals = []
        for lat in offsets:
            sx = fx - lat * sin_t
        sy = fy + lat * cos_t
        noise = np.random.normal(0.0, 2.0)
        v = np.clip(self.sample_point(sx, sy) + noise, 0.0, 100.0)
        vals.append(v)
        self.sensors = vals
        return vals
    
# --- Helpers matching C firmware ---
    def has_branch(self, x, y, d):
        if d == 0 and x >= self.params["max_col"]: return False
        if d == 2 and x <= 0: return False
        if d == 1 and y >= self.params["max_row"]: return False
        if d == 3 and y <= 0: return False
        return True

    def is_white_gap(self):return all(s < 45.0 for s in self.sensors)

    def is_white_debounced(self):
        if self.is_white_gap():
            self.gap_counter += 1
        else:
            self.gap_counter = 0
        return self.gap_counter >= 3
    
    def is_cross_bar(self):return self.sensors[0] >= 45.0 or self.sensors[2] >= 45.0

    def is_center_line(self):return self.sensors[1] >= 45.0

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
            self.pwm_left = np.clip(diff, -speed_limit, speed_limit)
            self.pwm_right = np.clip(-diff, -speed_limit, speed_limit)
        else:
            base = speed_limit - abs(diff)
            self.pwm_left = np.clip(dir_sign * base + diff, -speed_limit, speed_limit)
            self.pwm_right = np.clip(dir_sign * base - diff, -speed_limit, speed_limit)

    # --- Non-blocking Step Execution of C State Machine ---
    def step_controller(self):
        self.read_sensors()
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
                if cmd in (5, 6):  # ps1 / ps2 stop at entry 5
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
            if self.state_timer >= (self.params["blind_turn_ms"] * 0.2 / 1000.0):
                self.cur_dir = (self.cur_dir + (1 if cmd == 2 else 3)) % 4
                self._finish_cmd()
        elif self.substate == "TURN_SETTLE":
            self.follow_pd(0, 15.0)
            self.state_timer += self.dt
            if self.state_timer >= 0.08:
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

    # --- Differential-Drive Kinematics ---
    def step_physics(self):

        def pwm_to_vel(pwm, scale=1.0):
            if abs(pwm) < self.deadband:
                return 0.0
            eff = (abs(pwm) - self.deadband) / (100.0 - self.deadband)
            return math.copysign(eff * self.max_wheel_vel * scale, pwm)
        
        v_l = pwm_to_vel(self.pwm_left, 1.0)
        v_r = pwm_to_vel(self.pwm_right, self.params["mismatch"])
        v = 0.5 * (v_l + v_r)
        omega = (v_r - v_l) / self.wheel_base
        self.x += v * math.cos(self.theta) * self.dt
        self.y += v * math.sin(self.theta) * self.dt
        self.theta = (self.theta + omega * self.dt) % (2.0 * math.pi)
        self.sim_time += self.dt
        if len(self.trail) == 0 or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 4.0:
            self.trail.append((self.x, self.y))

        # --- Rendering ---
    def draw(self):
        self.canvas.delete("all")
        margin = 60.0
        max_dim = max(self.params["max_col"], self.params["max_row"], 1) * self.params["edge_len"]
        scale = (self.canvas_size - 2 * margin) / max_dim

        def to_px(wx, wy):
            cx = margin + wx * scale
            cy = self.canvas_size - (margin + wy * scale)
            return cx, cy
        
        L = self.params["edge_len"]
        lw_px = max(2, self.params["line_width"] * scale)

        # Draw grid lines
        for c in range(self.params["max_col"] + 1):
            x0, y0 = to_px(c * L, 0)
            x1, y1 = to_px(c * L, self.params["max_row"] * L)
            self.canvas.create_line(x0, y0, x1, y1, fill="#222222", width=lw_px)
        for r in range(self.params["max_row"] + 1):
            x0, y0 = to_px(0, r * L)
            x1, y1 = to_px(self.params["max_col"] * L, r * L)
            self.canvas.create_line(x0, y0, x1, y1, fill="#222222", width=lw_px)
        # Draw white gaps around every node
        g_start = self.params["gap_dist"]
        g_end = g_start + self.params["gap_width"]
        for c in range(self.params["max_col"] + 1):
            for r in range(self.params["max_row"] + 1):
                nx, ny = c * L, r * L
                for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                    gx0, gy0 = to_px(nx + dx * g_start, ny + dy * g_start)
                    gx1, gy1 = to_px(nx + dx * g_end, ny + dy * g_end)
                    self.canvas.create_line(gx0, gy0, gx1, gy1, fill="#f4f4f4", width=lw_px + 2)
        
        # Draw robot trail
        if len(self.trail) > 1:
            pts = [coord for p in self.trail for coord in to_px(p[0], p[1])]
            self.canvas.create_line(*pts, fill="#3b82f6", width=2)
        
        # Draw robot chassis
        rx, ry = to_px(self.x, self.y)
        rad = (self.wheel_base / 2.0) * scale
        self.canvas.create_oval(rx - rad, ry - rad, rx + rad, ry + rad, fill="#dbeafe", outline="#1d4ed8", width=2)
        # Heading arrow
        hx, hy = to_px(
        self.x + self.sensor_offset * math.cos(self.theta),
        self.y + self.sensor_offset * math.sin(self.theta)
        )
        self.canvas.create_line(rx, ry, hx, hy, fill="#1d4ed8", width=2, arrow=tk.LAST)
        # Draw 3 front sensors (green = on line >= 45, gray = off)
        cos_t = math.cos(self.theta)
        sin_t = math.sin(self.theta)
        fx = self.x + self.sensor_offset * cos_t
        fy = self.y + self.sensor_offset * sin_t
        for idx, lat in enumerate([self.sensor_spacing, 0.0, -self.sensor_spacing]):
            sx, sy = to_px(fx - lat * sin_t, fy + lat * cos_t)
            color = "#22c55e" if self.sensors[idx] >= 45.0 else "#9ca3af"
            self.canvas.create_oval(sx - 4, sy - 4, sx + 4, sy + 4, fill=color, outline="#111111")

    def _loop(self):
        if not self.running:
            return
        # Run 4 physics/control ticks per UI frame (~50 FPS)
        for _ in range(4):
            if self.running:
                self.step_controller();
                self.step_physics();
                self.draw();
                self.root.after(20, self._loop)

if __name__ == "__main__":
    root = tk.Tk()
    app = PocketBotGridSim(root)
    root.mainloop()