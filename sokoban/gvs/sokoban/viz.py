"""Live visualisation: camera view with overlay + top-down map panel.

Shows every detected marker with its ID, name, position (mm) and heading, the Pocketbot
safety zone, the planned route, the stand-off pose, task state and the final result."""
import math

import cv2
import numpy as np

COL = {"petoi": (0, 200, 255), "pocketbot": (0, 0, 255), "cylinder": (0, 220, 0), "target": (255, 120, 0),
       "corner": (200, 200, 200), "path": (255, 0, 255), "zone": (0, 0, 255), "text": (255, 255, 255)}


def _put(img, txt, org, scale=0.55, color=(255, 255, 255), thick=1):
    # OpenCV adds the thickness to every character advance, so a thicker black copy would
    # drift; draw the outline as shifted copies with the same thickness instead.
    x, y = org
    for dx, dy in ((-1, -1), (1, -1), (-1, 1), (1, 1), (0, 2), (2, 0)):
        cv2.putText(img, txt, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick, cv2.LINE_AA)
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def _kind(name):
    return "corner" if name.startswith("corner") else name


class Viz:
    def __init__(self, cfg, names, calib=None):
        self.cfg, self.names, self.calib = cfg, names, calib

    # ------------------------------------------------------------- camera overlay
    def overlay(self, frame, dets, world, task=None, extra=None):
        img = frame.copy()
        cal = self.calib
        s = max(0.6, img.shape[1] / 1600)
        if cal is not None:
            # arena outline
            cs = self.cfg.markers.corners
            poly = cal.to_image([cs[k] for k in sorted(cs)], 0)
            cv2.polylines(img, [poly.astype(np.int32)], True, (200, 200, 200), 1, cv2.LINE_AA)
            if task is not None:
                self._task_overlay(img, cal, world, task, s)
        for d in dets:
            name = self.names.get(d.id, f"id{d.id}")
            col = COL.get(_kind(name), (180, 180, 180))
            cv2.polylines(img, [d.corners.astype(np.int32)], True, col, 2, cv2.LINE_AA)
            c = d.corners
            top = ((c[0] + c[1]) / 2).astype(int)
            cen = d.centre.astype(int)
            cv2.arrowedLine(img, tuple(cen), tuple(top), col, 2, tipLength=0.4)
            label = f"{d.id} {name}"
            p = world.get(d.id) if world is not None else None
            if p is not None and not name.startswith("corner"):
                label += f" ({p.x:.0f},{p.y:.0f}) {math.degrees(p.theta):.0f}deg"
            _put(img, label, (int(c[:, 0].max()) + 6, int(c[:, 1].min()) + 4), 0.5 * s, col)
        # predicted (hidden) objects
        if world is not None and cal is not None:
            for mid, p in world.snapshot().items():
                if not p.seen and mid in self.names and not self.names[mid].startswith("corner"):
                    uv = cal.to_image([(p.x, p.y)], world.height(mid))[0].astype(int)
                    col = COL.get(_kind(self.names[mid]), (180, 180, 180))
                    cv2.circle(img, tuple(uv), 12, col, 1, cv2.LINE_AA)
                    _put(img, f"{mid} {self.names[mid]} (predicted{' / in claw' if p.attached else ''})",
                         (uv[0] + 14, uv[1]), 0.45 * s, col)
        if task is not None:
            self._hud(img, task, world, extra, s)
        elif extra:
            y = int(30 * s)
            for line in extra:
                _put(img, line, (10, y), 0.6 * s)
                y += int(26 * s)
        return img

    def _circle_img(self, cal, c, r, h=0.0, n=40):
        pts = [(c[0] + r * math.cos(a), c[1] + r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, n)]
        return cal.to_image(pts, h).astype(np.int32)

    def _task_overlay(self, img, cal, world, task, s):
        ov = img.copy()
        for ob in task.obstacles:
            if ob.name.startswith("pocketbot"):
                pts = self._capsule(ob)
                cv2.fillPoly(ov, [cal.to_image(pts, 0).astype(np.int32)], (0, 0, 255))
        cv2.addWeighted(ov, 0.25, img, 0.75, 0, img)
        p = world.get(task.ids["petoi"])
        if p is not None:
            cv2.polylines(img, [self._circle_img(cal, (p.x, p.y), task.robot_radius)], True, COL["petoi"], 1, cv2.LINE_AA)
            stop_r = self.cfg.safety.pocketbot_stop_dist
            pb = world.get(task.ids["pocketbot"])
            if pb is not None:
                cv2.polylines(img, [self._circle_img(cal, (pb.x, pb.y), stop_r)], True, (0, 0, 180), 1, cv2.LINE_AA)
        if task.path:
            pts = cal.to_image(task.path, 0).astype(np.int32)
            cv2.polylines(img, [pts], False, COL["path"], 2, cv2.LINE_AA)
            for k, q in enumerate(pts):
                cv2.circle(img, tuple(q), 5, COL["path"], -1)
        if task.standoff is not None and task.state not in ("DONE", "FAIL"):
            x, y, th = task.standoff
            a = cal.to_image([(x, y), (x + 60 * math.cos(th), y + 60 * math.sin(th))], 0).astype(int)
            cv2.arrowedLine(img, tuple(a[0]), tuple(a[1]), (255, 255, 0), 2, tipLength=0.4)
        if task.target_ref is not None:
            cv2.polylines(img, [self._circle_img(cal, task.target_ref, self.cfg.success.position_tol,
                                                 self.cfg.markers.target.height)], True, COL["target"], 1, cv2.LINE_AA)

    def _capsule(self, ob, n=16):
        ax, ay = ob.a
        bx, by = ob.b if ob.b is not None else ob.a
        ang = math.atan2(by - ay, bx - ax) if (bx, by) != (ax, ay) else 0.0
        pts = []
        for a in np.linspace(ang + math.pi / 2, ang + 3 * math.pi / 2, n):
            pts.append((ax + ob.r * math.cos(a), ay + ob.r * math.sin(a)))
        for a in np.linspace(ang - math.pi / 2, ang + math.pi / 2, n):
            pts.append((bx + ob.r * math.cos(a), by + ob.r * math.sin(a)))
        return pts

    def _hud(self, img, task, world, extra, s):
        h, w = img.shape[:2]
        lines = [f"STATE: {task.state}   t={task.elapsed:5.1f}s   replans={len(task.replans)}",
                 f"{task.status}"]
        if task.replans:
            lines.append(f"last replan: {task.replans[-1][1]}")
        if extra:
            lines += extra
        cv2.rectangle(img, (0, 0), (w, int((len(lines) * 26 + 12) * s)), (0, 0, 0), -1)
        y = int(26 * s)
        for i, line in enumerate(lines):
            col = (0, 255, 255) if i == 0 else (255, 255, 255)
            if task.safety_msg and i == 1:
                col = (0, 0, 255)
            _put(img, line, (10, y), 0.6 * s, col)
            y += int(26 * s)
        _put(img, "SPACE start  P pause  S e-stop  R reset  Q quit", (10, h - 12), 0.5 * s, (220, 220, 220))
        if task.result:
            txt = task.result
            col = (0, 200, 0) if txt == "SUCCESS" else (0, 0, 255)
            sz = cv2.getTextSize(txt, cv2.FONT_HERSHEY_DUPLEX, 3 * s, 6)[0]
            org = ((w - sz[0]) // 2, h // 2)
            cv2.rectangle(img, (org[0] - 20, org[1] - sz[1] - 20), (org[0] + sz[0] + 20, org[1] + 20), (0, 0, 0), -1)
            cv2.putText(img, txt, org, cv2.FONT_HERSHEY_DUPLEX, 3 * s, col, 6, cv2.LINE_AA)
            if task.reason:
                _put(img, task.reason[:90], (org[0], org[1] + int(50 * s)), 0.6 * s, col)

    # ------------------------------------------------------------- top-down map
    def map_panel(self, height, world, task=None, grid=None):
        cs = self.cfg.markers.corners
        pts = np.array(list(cs.values()), float)
        x0, y0 = pts.min(axis=0) - 100
        x1, y1 = pts.max(axis=0) + 100
        sc = height / (y1 - y0)
        W = int((x1 - x0) * sc)
        img = np.full((height, W, 3), 40, np.uint8)

        def P(x, y):  # arena -> panel px (y up)
            return int((x - x0) * sc), int(height - (y - y0) * sc)

        if grid is not None and grid.blocked is not None:
            blk = (grid.blocked * 255).astype(np.uint8)[::-1]
            gx0, gy0 = P(grid.xmin, grid.ymax)
            gx1, gy1 = P(grid.xmax, grid.ymin)
            if gx1 > gx0 and gy1 > gy0:
                m = cv2.resize(blk, (gx1 - gx0, gy1 - gy0), interpolation=cv2.INTER_NEAREST)
                roi = img[gy0:gy1, gx0:gx1]
                roi[m > 0] = (70, 50, 90)
        poly = [P(*cs[k]) for k in sorted(cs)]
        cv2.polylines(img, [np.array(poly, np.int32)], True, (200, 200, 200), 1)
        for k in sorted(cs):
            _put(img, str(k), P(*cs[k]), 0.45, (200, 200, 200))
        if task is not None and task.path:
            cv2.polylines(img, [np.array([P(*q) for q in task.path], np.int32)], False, COL["path"], 2, cv2.LINE_AA)
        if task is not None and task.standoff is not None:
            x, y, th = task.standoff
            cv2.arrowedLine(img, P(x, y), P(x + 60 * math.cos(th), y + 60 * math.sin(th)), (255, 255, 0), 2)
        if world is not None:
            for mid, p in world.snapshot().items():
                name = self.names.get(mid, f"id{mid}")
                if name.startswith("corner"):
                    continue
                col = COL.get(name, (180, 180, 180))
                r = {"petoi": self.cfg.petoi.radius, "pocketbot": self.cfg.markers.pocketbot.radius}.get(
                    name, self.cfg.markers.get(name, {}).get("radius", 30))
                cv2.circle(img, P(p.x, p.y), max(2, int(r * sc)), col, 2 if p.seen else 1, cv2.LINE_AA)
                cv2.line(img, P(p.x, p.y), P(p.x + r * math.cos(p.theta), p.y + r * math.sin(p.theta)), col, 2)
                _put(img, f"{mid}", P(p.x + r, p.y + r), 0.45, col)
        _put(img, "map (mm, top view)", (8, 18), 0.5, (200, 200, 200))
        return img

    def compose(self, cam_img, panel, scale):
        if panel is not None:
            h = cam_img.shape[0]
            if panel.shape[0] != h:
                panel = cv2.resize(panel, (int(panel.shape[1] * h / panel.shape[0]), h))
            cam_img = np.hstack([cam_img, panel])
        if scale != 1.0:
            cam_img = cv2.resize(cam_img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        return cam_img
