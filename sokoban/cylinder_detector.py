"""
cylinder_detector.py - find the grid board, zoom in on it, detect blue cylinders
================================================================================

The camera is fixed, so the board is always in the same place:
  1. CALIBRATE (once): find the white paper, then the black grid on it,
     and compute a perspective warp that "zooms" onto the grid.
     The result is saved to board_calibration.json and reused next time.
  2. EVERY FRAME: warp the frame to the zoomed top-down view, find the blue
     cylinders by colour, and snap each one to the nearest grid crossing.

Usage
-----
    python cylinder_detector.py photo.png              # one image -> saves photo_detected.png
    python cylinder_detector.py 0                      # live webcam 0
    python cylinder_detector.py video.mp4              # video file
    python cylinder_detector.py 0 --recalibrate        # ignore the saved calibration
    python cylinder_detector.py 0 --tune               # sliders to tune the blue colour
    python cylinder_detector.py --list-cameras         # which camera number is which?

Keys in live mode:  c = recalibrate   s = save snapshot   q / Esc = quit

Tip: calibrate with NO cylinders on the board, so no grid line is covered.
"""

import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

CALIB_FILE = "board_calibration.json"
ZOOM_WIDTH = 800            # width of the zoomed view in pixels
MARGIN = 0.12               # extra border around the grid in the zoomed view (fraction)

# Blue cylinder colour in OpenCV HSV (H: 0-180, S and V: 0-255)
BLUE_LOW = [90, 60, 60]
BLUE_HIGH = [130, 255, 255]


# ---------------------------------------------------------------------------
# PART 1 - Calibration: find the board and the grid
# ---------------------------------------------------------------------------

def order_corners(pts):
    """Sort 4 points as top-left, top-right, bottom-right, bottom-left."""
    pts = np.asarray(pts, dtype=np.float32).reshape(4, 2)
    s = pts.sum(axis=1)
    d = np.diff(pts, axis=1).ravel()
    return np.array([pts[np.argmin(s)], pts[np.argmin(d)],
                     pts[np.argmax(s)], pts[np.argmax(d)]], dtype=np.float32)


def four_corners(points):
    """The 4 corners of the smallest rotated rectangle around the points.
    (Perspective is corrected later in calibrate(), pass 2.)"""
    return order_corners(cv2.boxPoints(cv2.minAreaRect(points)))


def white_mask(frame):
    """Pixels that look like white paper: bright and with little colour.
    The brightness limit adapts to the camera exposure (Otsu threshold)."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    v = hsv[:, :, 2]
    otsu, _ = cv2.threshold(v, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    v_min = int(np.clip(otsu, 100, 200))
    mask = cv2.inRange(hsv, (0, 0, v_min), (180, 70, 255))
    h, w = frame.shape[:2]
    k = max(5, (min(h, w) // 40) | 1)                    # odd kernel size
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))


def find_paper_candidates(frame):
    """Big white areas that could be the board, best first.
    Areas touching the image border (reflections, the white rail) come last."""
    h, w = frame.shape[:2]
    contours, _ = cv2.findContours(white_mask(frame), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        area = cv2.contourArea(c)
        aspect = bw / float(bh)
        if area < 0.01 * w * h or not (0.3 < aspect < 3.3):
            continue
        touches_border = x <= 2 or y <= 2 or x + bw >= w - 2 or y + bh >= h - 2
        candidates.append((touches_border, -area, c))
    candidates.sort(key=lambda t: (t[0], t[1]))
    return [c for _, _, c in candidates]


def find_grid_corners(frame):
    """Find the 4 outer corners of the black grid printed on the paper."""
    candidates = find_paper_candidates(frame)
    if not candidates:
        raise RuntimeError("No white board found. Is the whole board visible?")
    for paper in candidates:
        corners = grid_on_paper(frame, paper)
        if corners is not None:
            return corners
    raise RuntimeError("White area found, but no grid lines on it.")


def grid_on_paper(frame, paper):
    """Corners of the grid lines on one paper candidate, or None."""
    h, w = frame.shape[:2]
    inside = np.zeros((h, w), np.uint8)
    cv2.drawContours(inside, [paper], -1, 255, -1)
    k = max(3, (min(h, w) // 100) | 1)
    inside = cv2.erode(inside, np.ones((k, k), np.uint8))   # stay away from paper edge

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    paper_pixels = gray[inside > 0]
    thresh, _ = cv2.threshold(paper_pixels.reshape(-1, 1), 0, 255,
                              cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    dark = ((gray < thresh) & (inside > 0)).astype(np.uint8) * 255
    # Keep only long thin lines (drops shadows, notches and dirt on the paper)
    _, _, paper_w, paper_h = cv2.boundingRect(paper)
    L = max(9, min(paper_w, paper_h) // 12)
    horizontal = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((1, L), np.uint8))
    vertical = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((L, 1), np.uint8))
    dark = cv2.bitwise_or(horizontal, vertical)
    pts = cv2.findNonZero(dark)
    if pts is None or len(pts) < 50:
        return None
    return four_corners(pts)


def find_lines(profile, min_fraction=0.5):
    """Positions where a dark-pixel profile is high (= a grid line).
    Lines much closer together than the usual spacing are false hits
    (e.g. the paper edge), so the weaker one of such a pair is dropped."""
    if profile.max() == 0:
        return []
    high = profile > min_fraction * profile.max()
    lines, start = [], None                      # (position, strength)
    for i, on in enumerate(list(high) + [False]):
        if on and start is None:
            start = i
        elif not on and start is not None:
            lines.append(((start + i - 1) / 2.0, profile[start:i].max()))
            start = None
    while len(lines) > 2:
        gaps = np.diff([pos for pos, _ in lines])
        i = int(np.argmin(gaps))
        if gaps[i] >= 0.5 * np.median(gaps):
            break
        lines.pop(i if lines[i][1] < lines[i + 1][1] else i + 1)
    return [pos for pos, _ in lines]


def zoom_target(inner_w, inner_h):
    """Size of the zoomed image and the margin around the grid."""
    m = MARGIN * inner_w
    return m, (int(round(inner_w + 2 * m)), int(round(inner_h + 2 * m)))


def lines_in_zoom(zoom, m, inner_w, inner_h):
    """Find the grid line positions in the zoomed view (inside the grid frame)."""
    gray = cv2.cvtColor(zoom, cv2.COLOR_BGR2GRAY)
    pad = int(0.015 * inner_w)
    x0, x1 = max(0, int(m) - pad), int(m + inner_w) + pad
    y0, y1 = max(0, int(m) - pad), int(m + inner_h) + pad
    region = gray[y0:y1, x0:x1]
    thresh, _ = cv2.threshold(region, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    dark = (region < thresh).astype(np.float32)
    cols = [x0 + x for x in find_lines(dark.sum(axis=0))]
    rows = [y0 + y for y in find_lines(dark.sum(axis=1))]
    if len(cols) < 2 or len(rows) < 2:
        raise RuntimeError("Could not find the grid lines.")
    return cols, rows


def calibrate(frame):
    """Compute the zoom warp and the grid line positions in the zoomed view.
    Pass 1: rough warp from a rectangle around the grid lines.
    Pass 2: refine the warp with ALL grid crossings, so the zoomed grid
            becomes perfectly regular (equal cells, straight lines)."""
    # --- Pass 1: rough warp from the outer corners ---
    corners = find_grid_corners(frame)
    tl, tr, br, bl = corners
    grid_w = (np.linalg.norm(tr - tl) + np.linalg.norm(br - bl)) / 2
    grid_h = (np.linalg.norm(bl - tl) + np.linalg.norm(br - tr)) / 2
    inner_w = ZOOM_WIDTH / (1 + 2 * MARGIN)
    inner_h = inner_w * grid_h / grid_w
    m, size = zoom_target(inner_w, inner_h)
    target = np.array([[m, m], [m + inner_w, m], [m + inner_w, m + inner_h],
                       [m, m + inner_h]], dtype=np.float32)
    H = cv2.getPerspectiveTransform(corners, target)
    cols, rows = lines_in_zoom(cv2.warpPerspective(frame, H, size), m, inner_w, inner_h)

    # --- Pass 2: map every crossing back to the camera image and fit a
    #     homography to a perfectly regular grid ---
    zoom_pts = np.array([[[x, y] for y in rows for x in cols]], dtype=np.float32)
    cam_pts = cv2.perspectiveTransform(zoom_pts, np.linalg.inv(H))[0]
    n_r, n_c = len(rows), len(cols)
    grid = cam_pts.reshape(n_r, n_c, 2)
    cell_w = np.linalg.norm(np.diff(grid, axis=1), axis=2).mean()
    cell_h = np.linalg.norm(np.diff(grid, axis=0), axis=2).mean()
    inner_h = inner_w * (cell_h * (n_r - 1)) / (cell_w * (n_c - 1))
    m, size = zoom_target(inner_w, inner_h)
    ideal = np.array([[m + inner_w * j / (n_c - 1), m + inner_h * i / (n_r - 1)]
                      for i in range(n_r) for j in range(n_c)], dtype=np.float32)
    H, _ = cv2.findHomography(cam_pts, ideal)
    cols, rows = lines_in_zoom(cv2.warpPerspective(frame, H, size), m, inner_w, inner_h)
    if (len(rows), len(cols)) != (n_r, n_c):
        raise RuntimeError("Grid lines changed between passes - recalibrate with an empty board.")

    outline = cv2.perspectiveTransform(np.array([[[m, m], [m + inner_w, m],
                                                  [m + inner_w, m + inner_h], [m, m + inner_h]]],
                                                dtype=np.float32), np.linalg.inv(H))[0]
    return {"corners": outline.tolist(), "zoom_size": list(size),
            "H": H.tolist(), "cols": cols, "rows": rows}


def save_calibration(calib, path=CALIB_FILE):
    with open(path, "w") as f:
        json.dump(calib, f, indent=2)


def load_calibration(path=CALIB_FILE):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        return json.load(f)


# ---------------------------------------------------------------------------
# PART 2 - Every frame: zoom in and find the cylinders
# ---------------------------------------------------------------------------

def find_cylinders(zoom, calib, low=BLUE_LOW, high=BLUE_HIGH, color_ranges=None):
    # This logic/func is from cylinder_det/cylinder_detector.py, modified by the
    # Sokoban integration to union HSV ranges (red wraps around hue 0/180).
    """Find blue blobs in the zoomed view and snap them to grid crossings.
    Returns a list of dicts sorted top-to-bottom, left-to-right."""
    hsv = cv2.cvtColor(zoom, cv2.COLOR_BGR2HSV)
    ranges = color_ranges or [(low, high)]
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in ranges:
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array(lower), np.array(upper)))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    cols, rows = calib["cols"], calib["rows"]
    spacing = min(np.diff(cols).min(), np.diff(rows).min())
    min_area = 0.02 * spacing ** 2                       # ignore tiny specks
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    found = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        (cx, cy), radius = cv2.minEnclosingCircle(c)
        circularity = area / (np.pi * radius ** 2 + 1e-6)
        if circularity < 0.5:
            continue                                     # not round -> not a cylinder top
        col = int(np.argmin([abs(cx - x) for x in cols]))
        row = int(np.argmin([abs(cy - y) for y in rows]))
        dist = np.hypot(cx - cols[col], cy - rows[row])
        found.append({"zoom_xy": (float(cx), float(cy)), "radius": float(radius),
                      "row": row, "col": col, "on_node": bool(dist < 0.35 * spacing)})
    found.sort(key=lambda f: (f["row"], f["col"]))
    for i, f in enumerate(found, 1):
        f["id"] = f"C{i}"
    return found, mask


# ---------------------------------------------------------------------------
# PART 3 - Drawing
# ---------------------------------------------------------------------------

def draw_zoom(zoom, calib, cylinders):
    out = zoom.copy()
    for y in calib["rows"]:
        for x in calib["cols"]:
            cv2.circle(out, (int(x), int(y)), 4, (0, 0, 255), -1)       # grid crossings
    for f in cylinders:
        cx, cy = map(int, f["zoom_xy"])
        colour = (0, 200, 0) if f["on_node"] else (0, 140, 255)
        cv2.circle(out, (cx, cy), int(f["radius"]), colour, 3)
        label = f"{f['id']} ({f['row']},{f['col']})" + ("" if f["on_node"] else " ?")
        cv2.putText(out, label, (cx + int(f["radius"]) + 4, cy - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, label, (cx + int(f["radius"]) + 4, cy - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2, cv2.LINE_AA)
    text = f"{len(cylinders)} cylinder(s)   grid {len(calib['rows'])}x{len(calib['cols'])} crossings"
    cv2.putText(out, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(out, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def draw_camera(frame, calib, cylinders):
    """Original camera view with the board outline and detections mapped back."""
    out = frame.copy()
    corners = np.array(calib["corners"], dtype=np.int32)
    cv2.polylines(out, [corners], True, (0, 255, 255), 2)
    if cylinders:
        Hinv = np.linalg.inv(np.array(calib["H"]))
        pts = np.array([[f["zoom_xy"] for f in cylinders]], dtype=np.float32)
        for f, (x, y) in zip(cylinders, cv2.perspectiveTransform(pts, Hinv)[0]):
            cv2.circle(out, (int(x), int(y)), 6, (0, 200, 0), 2)
            cv2.putText(out, f["id"], (int(x) + 8, int(y) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 2, cv2.LINE_AA)
    return out


def side_by_side(left, right):
    """Put two images next to each other at the same height."""
    h = right.shape[0]
    scale = h / left.shape[0]
    left = cv2.resize(left, (int(left.shape[1] * scale), h))
    return np.hstack([left, right])


def report(cylinders):
    for f in cylinders:
        where = f"crossing (row {f['row']}, col {f['col']})"
        if not f["on_node"]:
            where = "between crossings, nearest " + where
        print(f"  {f['id']}: {where}")


# ---------------------------------------------------------------------------
# PART 4 - Main: image, video or live camera
# ---------------------------------------------------------------------------

def get_calibration(frame, recalibrate):
    calib = None if recalibrate else load_calibration()
    if calib is None:
        calib = calibrate(frame)
        save_calibration(calib)
        print(f"Calibrated: grid with {len(calib['rows'])} rows x {len(calib['cols'])} "
              f"columns of crossings. Saved to {CALIB_FILE}")
    else:
        print(f"Using saved calibration from {CALIB_FILE} (use --recalibrate to redo)")
    return calib


def process(frame, calib, low, high, color_ranges=None):
    size = tuple(calib["zoom_size"])
    zoom = cv2.warpPerspective(frame, np.array(calib["H"]), size)
    cylinders, mask = find_cylinders(zoom, calib, low, high, color_ranges)
    view = side_by_side(draw_camera(frame, calib, cylinders), draw_zoom(zoom, calib, cylinders))
    return cylinders, view, mask


def run_image(path, args):
    frame = cv2.imread(path)
    if frame is None:
        sys.exit(f"Cannot read image {path}")
    calib = get_calibration(frame, args.recalibrate)
    cylinders, view, _ = process(frame, calib, BLUE_LOW, BLUE_HIGH)
    print(f"Found {len(cylinders)} cylinder(s):")
    report(cylinders)
    out = os.path.splitext(path)[0] + "_detected.png"
    cv2.imwrite(out, view)
    print(f"Saved {out}")
    if not args.no_window:
        cv2.imshow("Cylinders (press any key)", view)
        cv2.waitKey(0)


BLACK_HINT = ("camera picture is black - close other programs using the camera "
              "(camera app, Teams, browser) and check the lens is not covered")


def frame_is_black(frame):
    return frame is None or frame.mean() < 8


def open_camera(source, quiet=False):
    """Open a camera number or a video file. On Windows, try DirectShow first
    and Media Foundation second, and keep the one that gives a real picture."""
    if not source.isdigit():
        return cv2.VideoCapture(source)
    backends = [cv2.CAP_DSHOW, cv2.CAP_MSMF] if os.name == "nt" else [cv2.CAP_ANY]
    for backend in backends:
        cap = cv2.VideoCapture(int(source), backend)
        if not cap.isOpened():
            continue
        frame = None
        for _ in range(30):                  # first frames are often black: let it warm up
            ok, f = cap.read()
            if ok:
                frame = f
        if not frame_is_black(frame):
            return cap
        cap.release()
    if not quiet:
        print(f"Warning: camera {source}: {BLACK_HINT}")
    return cv2.VideoCapture(int(source), backends[0])


def list_cameras(max_index=5):
    """Save one picture from every camera found, to see which number is which."""
    print("Looking for cameras ...")
    for i in range(max_index + 1):
        cap = open_camera(str(i), quiet=True)
        ok, frame = cap.read() if cap.isOpened() else (False, None)
        cap.release()
        if ok:
            name = f"camera_{i}.png"
            cv2.imwrite(name, frame)
            note = "  (BLACK picture - in use by another program or lens covered?)" \
                if frame_is_black(frame) else ""
            print(f"  camera {i}: {frame.shape[1]}x{frame.shape[0]}  -> saved {name}{note}")
        else:
            print(f"  camera {i}: none")
    print("Open the camera_*.png files and use the number of the overhead camera.")


def save_debug(frame):
    cv2.imwrite("debug_frame.png", frame)
    cv2.imwrite("debug_white.png", white_mask(frame))
    print("  Saved debug_frame.png (what the camera sees) and "
          "debug_white.png (what counts as white paper).")


def wait_for_board(cap, args):
    """Show the live picture until the board is found (retries every second)."""
    calib = None if args.recalibrate else load_calibration()
    if calib is not None:
        print(f"Using saved calibration from {CALIB_FILE} (use --recalibrate to redo)")
        return calib
    last_try, last_error, debug_saved = 0, "", False
    while True:
        ok, frame = cap.read()
        if not ok:
            sys.exit("No frame from the camera")
        if time.time() - last_try > 1.0:
            last_try = time.time()
            try:
                if frame_is_black(frame):
                    raise RuntimeError(BLACK_HINT)
                calib = calibrate(frame)
                save_calibration(calib)
                print(f"Calibrated: grid with {len(calib['rows'])} rows x "
                      f"{len(calib['cols'])} columns of crossings. Saved to {CALIB_FILE}")
                return calib
            except RuntimeError as e:
                if str(e) != last_error:
                    print("Searching for the board:", e)
                    last_error = str(e)
                if not debug_saved:
                    save_debug(frame)
                    debug_saved = True
        view = frame.copy()
        for i, text in enumerate(["Board not found:", last_error,
                                  "Make the whole board visible. q = quit"]):
            cv2.putText(view, text, (10, 30 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.imshow("Cylinders", view)
        cv2.imshow("What counts as white paper", white_mask(frame))
        if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
            sys.exit(0)


def run_stream(source, args):
    cap = open_camera(source)
    if not cap.isOpened():
        sys.exit(f"Cannot open camera / video {source}. Try: python cylinder_detector.py --list-cameras")
    calib = wait_for_board(cap, args)
    cv2.destroyAllWindows()
    ok, frame = cap.read()

    low, high = list(BLUE_LOW), list(BLUE_HIGH)
    if args.tune:
        cv2.namedWindow("tune")
        for i, name in enumerate(("H", "S", "V")):
            cv2.createTrackbar(f"{name} low", "tune", low[i], 180 if i == 0 else 255, lambda v: None)
            cv2.createTrackbar(f"{name} high", "tune", high[i], 180 if i == 0 else 255, lambda v: None)

    last_print = ""
    while ok:
        if args.tune:
            low = [cv2.getTrackbarPos(f"{n} low", "tune") for n in "HSV"]
            high = [cv2.getTrackbarPos(f"{n} high", "tune") for n in "HSV"]
        cylinders, view, mask = process(frame, calib, low, high)
        cv2.imshow("Cylinders", view)
        if args.tune:
            cv2.imshow("tune", mask)
        summary = " ".join(f"{f['id']}({f['row']},{f['col']})" for f in cylinders)
        if summary != last_print:                       # only print when something changes
            print(time.strftime("%H:%M:%S"), summary or "no cylinders")
            last_print = summary

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("c"):
            try:
                calib = calibrate(frame)
                save_calibration(calib)
                print("Recalibrated.")
            except RuntimeError as e:
                print("Calibration failed:", e)
        if key == ord("s"):
            name = time.strftime("snapshot_%H%M%S.png")
            cv2.imwrite(name, view)
            print("Saved", name)
        ok, frame = cap.read()
    cap.release()
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description="Zoom onto the grid board and detect blue cylinders.")
    ap.add_argument("source", nargs="?", help="image file, video file, or camera number (e.g. 0)")
    ap.add_argument("--recalibrate", action="store_true", help="find the board again")
    ap.add_argument("--tune", action="store_true", help="show sliders to tune the blue colour")
    ap.add_argument("--no-window", action="store_true", help="image mode: don't open a window")
    ap.add_argument("--list-cameras", action="store_true",
                    help="save a picture from every camera to find the right number")
    args = ap.parse_args()

    if args.list_cameras:
        list_cameras()
        return
    if args.source is None:
        ap.error("give an image, a video or a camera number (or use --list-cameras)")

    is_image = os.path.splitext(args.source)[1].lower() in (".png", ".jpg", ".jpeg", ".bmp")
    try:
        if is_image:
            run_image(args.source, args)
        else:
            run_stream(args.source, args)
    except RuntimeError as e:
        if is_image:
            save_debug(cv2.imread(args.source))
        sys.exit(f"Error: {e}")


if __name__ == "__main__":
    main()
