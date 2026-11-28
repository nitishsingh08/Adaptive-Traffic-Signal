"""
TrafficAI — Adaptive Traffic Signal Control Center
===================================================
All-in-one GUI Dashboard with:
  - Instant live video stream on startup
  - Real-time vehicle detection & lane counting
  - On-screen interactive ROI lane editor (draw North, East, South, West)
  - 3D signal towers, 3D lane counters and a live isometric junction view
  - Interactive 3D junction (drag, zoom, rotate between four camera angles)
  - Non-blocking ESP32 hardware communicator

Design language: "asphalt and road paint". Solid colours only (no gradients).
Depth comes from stacked flat-shaded layers: extruded slabs, glossy lamps,
and an isometric junction drawn with the same technique.
"""

import os
import sys
import math
import json
import random
import time
import threading
import requests
import cv2
import numpy as np
import tkinter as tk
from collections import deque
from PIL import Image, ImageTk
import customtkinter as ctk
from signal_timers import (
    PhaseTimer, DemoCycle, phase_green_times, draw_cv_timer, draw_tile_timer,
    draw_tile_warning, draw_pole_timer, make_lane_chip, emergency_states,
    emergency_info, blink_on, EmergencyBuzzer, open_emergency_dialog,
    draw_emergency_overlay, manual, parse_manual_value, HIGH_FROM, MID_FROM,
    HIGH_SECONDS, MID_SECONDS, LOW_SECONDS,
)


# ─── COLOUR HELPERS ───────────────────────────────────────────────────────────
def _rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def _hex(r, g, b):
    return "#%02x%02x%02x" % tuple(max(0, min(255, int(v))) for v in (r, g, b))


def shade(h, f):
    """Darken (f<1) or lighten (f>1) a hex colour."""
    r, g, b = _rgb(h)
    return _hex(r * f, g * f, b * f)


def mix(a, b, t):
    """Blend colour a towards colour b by t (0..1)."""
    ra, ga, ba = _rgb(a)
    rb, gb, bb = _rgb(b)
    return _hex(ra + (rb - ra) * t, ga + (gb - ga) * t, ba + (bb - ba) * t)


def hex_to_bgr(h):
    r, g, b = _rgb(h)
    return (b, g, r)


# ─── CONFIGURATION ────────────────────────────────────────────────────────────
CONFIG_FILE = "app_settings.json"
ROI_FILE    = "roi_config.json"

DEFAULT_SETTINGS = {
    "camera_source": "1",
    "esp32_ip": "10.29.230.43",
    "esp32_port": 80,
    "send_interval": 1.5,
    "min_contour_area": 300,
    "threshold_value": 25,
    "blur_kernel": 9,
    "morph_kernel": 5,
    "bg_frames": 60,
    "min_box_width": 18,
    "min_box_height": 15,
    "max_box_aspect_ratio": 5.5,
    "use_clahe": False,
    "chroma_weight": 2.0,
    "exposure_comp": True,
    "bg_update_rate": 0.0,
    "ref_box_area": 0,
    "debug_blobs": False,
}

ROI_NAMES = ["North", "East", "South", "West"]
ROI_HEX = {
    "North": "#4CC9F0",   # cyan
    "East":  "#FFD166",   # sun yellow
    "South": "#06D6A0",   # mint
    "West":  "#F28CC8",   # pink
}
ROI_COLORS = {name: hex_to_bgr(h) for name, h in ROI_HEX.items()}   # OpenCV BGR

# ─── CORE PROCESSING ENGINE ───────────────────────────────────────────────────
class TrafficEngine:
    def __init__(self, settings):
        self.settings = settings
        self.cap = None
        self.running = False
        self.detecting = True

        self.rois = self.load_rois()
        self.counts = {name: 0 for name in ROI_NAMES}
        self.count_history = {name: deque(maxlen=7) for name in ROI_NAMES}
        self.contours_by_roi = {name: [] for name in ROI_NAMES}
        self.controller_state = None
        self.recommended_phase = "North + South"

        self.bg_float = None
        self.is_building_bg = False
        self.bg_progress = 0
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.esp32_status = "Not Connected"
        self.esp32_ok = False
        self.manual_counts = None

        self.lock = threading.Lock()
        self.current_frame = None
        self.fg_mask = None
        self.fps = 0
        self.frame_count = 0
        self.fps_timer = time.time()

    def load_rois(self):
        if os.path.exists(ROI_FILE):
            try:
                with open(ROI_FILE, "r") as f:
                    data = json.load(f)
                    return {k: tuple(v) for k, v in data.items() if k in ROI_NAMES}
            except Exception as e:
                print(f"[WARN] Could not load ROIs: {e}")
        # Default placeholder layout
        return {
            "North": (180, 40, 140, 180),
            "East":  (340, 150, 180, 140),
            "South": (180, 260, 140, 180),
            "West":  (40, 150, 180, 140)
        }

    def save_rois(self):
        try:
            with open(ROI_FILE, "w") as f:
                json.dump({k: list(v) for k, v in self.rois.items()}, f, indent=2)
            print("[INFO] ROIs saved successfully!")
            return True
        except Exception as e:
            print(f"[ERROR] Save failed: {e}")
            return False

    def open_camera(self):
        src_str = str(self.settings.get("camera_source", "1")).strip()
        src = int(src_str) if src_str.isdigit() else src_str
        print(f"[INFO] Opening camera source: {src}")

        if self.cap:
            try:
                self.cap.release()
            except Exception:
                pass

        cap = cv2.VideoCapture(src)
        if not cap.isOpened():
            print(f"[ERROR] Failed to open camera {src}")
            return False

        # Drain 2 placeholder frames
        for _ in range(2):
            cap.read()

        self.cap = cap

        # Auto-scale ROIs if they were saved for 1280x720 and camera is 640x480
        ret, test_frame = cap.read()
        if ret and test_frame is not None:
            fh, fw = test_frame.shape[:2]
            scaled = {}
            for name, roi in self.rois.items():
                rx, ry, rw, rh = roi
                if rx + rw > fw or ry + rh > fh:
                    # Scale down from 1280x720
                    sx = fw / 1280.0
                    sy = fh / 720.0
                    scaled[name] = (int(rx * sx), int(ry * sy), max(20, int(rw * sx)), max(20, int(rh * sy)))
                else:
                    scaled[name] = roi
            self.rois = scaled

        return True

    def trigger_rebuild_background(self):
        self.is_building_bg = True
        self.bg_progress = 0
        self._bg_accum = None
        self._bg_count = 0
        for history in self.count_history.values():
            history.clear()
        with self.lock:
            self.counts = {name: 0 for name in ROI_NAMES}
            self.contours_by_roi = {name: [] for name in ROI_NAMES}

    def preprocess_frame(self, frame, blur_kernel):
        """Return a blurred LAB image, retaining brightness and colour changes."""
        blurred = cv2.GaussianBlur(frame, blur_kernel, 0)
        lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)
        if self.settings.get("use_clahe", False):
            lab[:, :, 0] = self.clahe.apply(lab[:, :, 0])
        return lab.astype(np.float32)

    def compute_foreground(self, lab, threshold):
        bg = self.bg_float
        if self.settings.get("exposure_comp", True):
            bg_med = np.median(bg[::4, ::4].reshape(-1, 3), axis=0)
            frame_med = np.median(lab[::4, ::4].reshape(-1, 3), axis=0)
            lab = lab + np.clip(bg_med - frame_med, -25, 25).astype(np.float32)
        diff = np.abs(bg - lab)
        diff[:, :, 1:] *= float(self.settings.get("chroma_weight", 2.0))
        diff = np.clip(np.max(diff, axis=2), 0, 255).astype(np.uint8)
        _, mask = cv2.threshold(diff, threshold, 255, cv2.THRESH_BINARY)
        rate = float(self.settings.get("bg_update_rate", 0.0))
        if rate > 0:
            protected = cv2.dilate(mask, np.ones((21, 21), np.uint8))
            cv2.accumulateWeighted(lab, self.bg_float, rate,
                                   mask=(protected == 0).astype(np.uint8) * 255)
        return mask

    @staticmethod
    def merge_vehicle_boxes(boxes, gap=8):
        """Merge fragmented pieces of one vehicle without joining nearby cars."""
        boxes = [tuple(map(int, box)) for box in boxes]
        changed = True
        while changed:
            changed = False
            result = []
            while boxes:
                bx, by, bw, bh = boxes.pop()
                bx2, by2 = bx + bw, by + bh
                for i, (mx, my, mw, mh) in enumerate(boxes):
                    mx2, my2 = mx + mw, my + mh
                    separated = (bx > mx2 + gap or mx > bx2 + gap or
                                 by > my2 + gap or my > by2 + gap)
                    if not separated:
                        boxes.pop(i)
                        boxes.append((min(bx, mx), min(by, my),
                                      max(bx2, mx2) - min(bx, mx),
                                      max(by2, my2) - min(by, my)))
                        changed = True
                        break
                else:
                    result.append((bx, by, bw, bh))
            boxes = result
        return boxes

    def count_cars_in_roi(self, fg_mask, roi):
        x, y, w, h = roi
        fh, fw = fg_mask.shape[:2]
        x1, y1 = max(0, x), max(0, y)
        x2, y2 = min(fw, x + w), min(fh, y + h)
        if x2 <= x1 or y2 <= y1:
            return 0, []

        roi_mask = fg_mask[y1:y2, x1:x2]

        # Tune cleanup from the dashboard setting while keeping an odd kernel.
        morph_size = max(3, int(self.settings.get("morph_kernel", 5)))
        if morph_size % 2 == 0:
            morph_size += 1
        close_size = morph_size * 2 + 1
        k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (close_size, close_size))
        cleaned = cv2.morphologyEx(roi_mask, cv2.MORPH_CLOSE, k_close)

        # Remove small sensor speckles with opening
        k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (morph_size, morph_size))
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, k_open)

        # A small dilation connects a vehicle's broken edges without combining a queue.
        cleaned = cv2.dilate(cleaned, k_open, iterations=1)

        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = int(self.settings.get("min_contour_area", 400))
        min_width = int(self.settings.get("min_box_width", 18))
        min_height = int(self.settings.get("min_box_height", 15))
        max_aspect = float(self.settings.get("max_box_aspect_ratio", 5.5))
        boxes = []
        for contour in contours:
            area = cv2.contourArea(contour)
            bx, by, bw, bh = cv2.boundingRect(contour)
            aspect = max(bw / max(bh, 1), bh / max(bw, 1))
            if area >= min_area and bw >= min_width and bh >= min_height and aspect <= max_aspect:
                boxes.append((bx, by, bw, bh))

        merged_boxes = self.merge_vehicle_boxes(boxes)
        ref_area = float(self.settings.get("ref_box_area", 0))
        total = 0
        for bx, by, bw, bh in merged_boxes:
            pixels = cv2.countNonZero(cleaned[by:by + bh, bx:bx + bw])
            total += max(1, int(round(pixels / ref_area))) if ref_area > 0 else 1
        return total, merged_boxes

    def video_loop(self):
        k_size = self.settings["blur_kernel"]
        blur_kernel = (k_size, k_size) if k_size % 2 == 1 else (k_size + 1, k_size + 1)
        n_bg = max(1, int(self.settings.get("bg_frames", 30)))

        while self.running:
            if not self.cap or not self.cap.isOpened():
                time.sleep(0.08)
                continue

            ret, frame = self.cap.read()
            if not ret or frame is None:
                time.sleep(0.02)
                continue

            # Update FPS
            self.frame_count += 1
            now = time.time()
            if now - self.fps_timer >= 1.0:
                self.fps = self.frame_count
                self.frame_count = 0
                self.fps_timer = now

            # Always update current_frame immediately so the GUI is live!
            with self.lock:
                self.current_frame = frame

            # Calibration phase (single thread safe)
            if self.is_building_bg:
                lab = self.preprocess_frame(frame, blur_kernel)
                if getattr(self, "_bg_accum", None) is None:
                    self._bg_accum = np.zeros_like(lab, dtype=np.float32)
                cv2.accumulate(lab, self._bg_accum)
                self._bg_count += 1

                self.bg_progress = int((self._bg_count / n_bg) * 100)
                if self._bg_count >= n_bg:
                    self.bg_float = self._bg_accum / self._bg_count
                    self.is_building_bg = False
                    self._bg_accum = None
                    with self.lock:
                        self.fg_mask = np.zeros(lab.shape[:2], dtype=np.uint8)
                    print("[INFO] Background model ready!")
                continue

            if self.detecting and self.bg_float is not None:
                thresh_val = int(self.settings.get("threshold_value", 25))
                lab = self.preprocess_frame(frame, blur_kernel)
                fg = self.compute_foreground(lab, thresh_val)
                raw_counts = {}
                new_contours = {}
                for name in ROI_NAMES:
                    if name in self.rois:
                        raw_counts[name], new_contours[name] = self.count_cars_in_roi(fg, self.rois[name])

                new_counts = {}
                for name in ROI_NAMES:
                    raw_cnt = raw_counts.get(name, 0)
                    # Apply temporal median filter to eliminate one-frame flicker.
                    self.count_history[name].append(raw_cnt)
                    new_counts[name] = int(np.median(list(self.count_history[name])))

                with self.lock:
                    self.counts.update(new_counts)
                    self.contours_by_roi = new_contours
                    self.fg_mask = fg

                    north_south = self.counts["North"] + self.counts["South"]
                    east_west = self.counts["East"] + self.counts["West"]
                    self.recommended_phase = (
                        "North + South" if north_south >= east_west else "East + West"
                    )

            time.sleep(0.01)

    def esp32_sender_loop(self):
        while self.running:
            time.sleep(self.settings.get("send_interval", 1.5))
            if not self.running:
                continue

            ip = str(self.settings.get("esp32_ip", "")).strip()
            port = self.settings.get("esp32_port", 80)
            if not ip or ip == "0.0.0.0":
                continue

            url = f"http://{ip}:{port}/counts"
            with self.lock:
                active_counts = dict(self.manual_counts) if self.manual_counts is not None else self.counts.copy()
                payload = {k.lower(): v for k, v in active_counts.items()}
                payload["green_ns"], payload["green_ew"] = phase_green_times(active_counts)

            try:
                resp = requests.post(url, json=payload, timeout=1.8)
                ok = resp.status_code == 200
                state = None
                if ok:
                    try:
                        state = resp.json().get("state")
                    except ValueError:
                        # Older firmware returns plain "OK". It still receives counts,
                        # but the dashboard cannot safely claim a live signal state.
                        pass
                with self.lock:
                    self.esp32_ok = ok
                    self.controller_state = state
                    self.esp32_status = f"Connected (HTTP {resp.status_code})" if ok else f"HTTP {resp.status_code}"
            except Exception as e:
                with self.lock:
                    self.esp32_ok = False
                    self.controller_state = None
                    self.esp32_status = f"Offline ({type(e).__name__})"

    def set_emergency(self, lane, wait=False):
        """Tell the ESP32 to start (lane name) or end (None) emergency mode."""
        def send():
            ip = str(self.settings.get("esp32_ip", "")).strip()
            port = self.settings.get("esp32_port", 80)
            if not ip or ip == "0.0.0.0":
                return
            try:
                requests.post(f"http://{ip}:{port}/emergency",
                              json={"lane": (lane or "").lower()}, timeout=0.9)
            except Exception as exc:
                print(f"[WARN] Emergency message not delivered: {exc}")
        if wait:
            send()
        else:
            threading.Thread(target=send, daemon=True).start()

    def start(self):
        if self.running:
            return True
        if not self.open_camera():
            return False
        self.running = True

        self.trigger_rebuild_background()

        # Start Video Thread (the ONLY thread reading the camera)
        t_video = threading.Thread(target=self.video_loop, daemon=True)
        t_video.start()

        # Start ESP32 Transmitter Thread
        t_esp = threading.Thread(target=self.esp32_sender_loop, daemon=True)
        t_esp.start()
        return True

    def stop(self):
        self.running = False
        if self.cap:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None


# ─── DESIGN SYSTEM ────────────────────────────────────────────────────────────
# Asphalt and road paint. Every colour is a flat, solid value.
BG        = "#0E1217"   # window
SURFACE   = "#171D24"   # panels
RAISED    = "#26303B"   # raised controls
EDGE      = "#2B3541"   # hairlines
INK       = "#EAEFF5"   # primary text
MUTED     = "#8D9AAB"   # secondary text
FAINT     = "#566272"
ACCENT    = "#3B8BFF"   # road-sign blue
ACCENT_HI = "#5E9FFF"
GOOD      = "#2FD07A"
WARN      = "#FFB52E"
BAD       = "#FF5468"

TILE_FACE  = "#28323E"
TILE_SIDE  = "#0F1419"
TILE_LIGHT = "#3A4756"
HOUSING    = "#0A0D11"
HOUSING_SIDE = "#05070A"
BEZEL      = "#1C232B"

# key, lit colour, unlit colour
LAMPS = (
    ("red",    "#FF4D5E", "#3C1B21"),
    ("yellow", "#FFB52E", "#3A2E14"),
    ("green",  "#2FD07A", "#14321F"),
)
LAMP_HEX = {key: on for key, on, _ in LAMPS}

FONT_UI  = "Segoe UI"
FONT_NUM = "Bahnschrift"     # DIN-style road-sign face; ships with Windows 10+


# ─── 3D DRAWING PRIMITIVES (solid colours only) ───────────────────────────────
def rr(x1, y1, x2, y2, r, steps=5):
    """Flat point list for a rounded rectangle polygon."""
    r = max(0, min(r, (x2 - x1) / 2, (y2 - y1) / 2))
    pts = []
    for cx, cy, a0 in ((x2 - r, y1 + r, -90), (x2 - r, y2 - r, 0),
                       (x1 + r, y2 - r, 90), (x1 + r, y1 + r, 180)):
        for k in range(steps + 1):
            a = math.radians(a0 + k * 90.0 / steps)
            pts += [cx + r * math.cos(a), cy + r * math.sin(a)]
    return pts


def draw_slab(c, x1, y1, x2, y2, r, face, side, depth, lift=0, light=None):
    """A block with real thickness.

    The extrusion is a stack of darker copies stepped towards the bottom-right;
    the face sits on top. `lift` pushes the face down into the block, which is
    how presses and count changes are animated.
    """
    lift = max(0, min(lift, depth))
    d = depth - lift
    fx1, fy1, fx2, fy2 = x1 + lift, y1 + lift, x2 + lift, y2 + lift
    for i in range(d, 0, -1):
        c.create_polygon(rr(fx1 + i, fy1 + i, fx2 + i, fy2 + i, r),
                         fill=side, outline="")
    c.create_polygon(rr(fx1, fy1, fx2, fy2, r), fill=face, outline="")
    if light:
        c.create_line(fx1 + r, fy1 + 1, fx2 - r, fy1 + 1, fill=light)


def draw_lamp(c, cx, cy, r, on_hex, off_hex, lit):
    """A glossy lamp built from three flat discs and a highlight."""
    if lit:
        c.create_oval(cx - r - 6, cy - r - 6, cx + r + 6, cy + r + 6,
                      fill=mix(on_hex, HOUSING, 0.78), outline="")
        c.create_oval(cx - r - 3.5, cy - r - 3.5, cx + r + 3.5, cy + r + 3.5,
                      fill=mix(on_hex, HOUSING, 0.55), outline="")
    c.create_oval(cx - r - 2, cy - r - 2, cx + r + 2, cy + r + 2,
                  fill=BEZEL, outline="")
    base = on_hex if lit else off_hex
    c.create_oval(cx - r, cy - r, cx + r, cy + r, fill=shade(base, 0.68), outline="")
    c.create_oval(cx - r * 0.9 - r * 0.1, cy - r * 0.9 - r * 0.1,
                  cx + r * 0.9 - r * 0.1, cy + r * 0.9 - r * 0.1,
                  fill=base, outline="")
    hl = mix(base, "#FFFFFF", 0.78 if lit else 0.16)
    c.create_oval(cx - r * 0.55, cy - r * 0.62, cx - r * 0.1, cy - r * 0.2,
                  fill=hl, outline="")


def draw_signal(c, x, y, w, h, state, depth=4):
    """Traffic-signal housing. state: 'red' | 'yellow' | 'green' | 'off'."""
    draw_slab(c, x, y, x + w, y + h, 8, HOUSING, HOUSING_SIDE, depth,
              light="#222A33")
    slot = h / 3.0
    r = min((w - 12) / 2.0, slot / 2.0 - 4)
    for i, (key, on_hex, off_hex) in enumerate(LAMPS):
        draw_lamp(c, x + w / 2.0, y + slot * (i + 0.5), r, on_hex, off_hex,
                  state == key)


def draw_button(c, W, H, depth, label, color, text_color, font, hover, pressed):
    face = mix(color, "#FFFFFF", 0.10) if hover else color
    lift = depth - 1 if pressed else 0
    draw_slab(c, 0, 0, W - depth, H - depth, 9, face, shade(color, 0.52),
              depth, lift, light=mix(face, "#FFFFFF", 0.28))
    c.create_text((W - depth) / 2 + lift, (H - depth) / 2 + lift,
                  text=label, fill=text_color, font=font)


def draw_tile(c, W, H, name, color, count, state, lift, timer=None):
    """Lane counter: extruded slab, lane tab, big number, density cubes, signal."""
    depth = 7
    x1, y1, x2, y2 = 2, 2, W - depth - 2, H - depth - 2
    draw_slab(c, x1, y1, x2, y2, 12, TILE_FACE, TILE_SIDE, depth, lift,
              light=TILE_LIGHT)
    o = lift
    fh = y2 - y1
    c.create_polygon(rr(x1 + 10 + o, y1 + 14 + o, x1 + 15 + o, y1 + fh - 14 + o, 2),
                     fill=color, outline="")
    c.create_text(x1 + 26 + o, y1 + 22 + o, anchor="w", text=f"{name} road",
                  fill=INK, font=(FONT_UI, 11, "bold"))
    c.create_text(x1 + 24 + o, y1 + 58 + o, anchor="w", text=str(count),
                  fill=INK, font=(FONT_NUM, 30, "bold"))
    c.create_text(x1 + 26 + o, y1 + 88 + o, anchor="w",
                  text="vehicle" if count == 1 else "vehicles",
                  fill=MUTED, font=(FONT_UI, 10))
    if timer and timer["warn"]:
        draw_tile_warning(c, x1 + 26 + o, y1 + 104 + o)
    else:
        for i in range(8):
            cx = x1 + 26 + o + i * 13
            cy = y1 + 100 + o
            lit = i < count
            draw_slab(c, cx, cy, cx + 10, cy + 8, 2,
                      color if lit else "#323D4A",
                      shade(color, 0.5) if lit else "#1A2129", 2)
    if timer:
        draw_tile_timer(c, x1 + 106 + o, y1 + 58 + o, timer)
    draw_signal(c, x2 - 48 + o, y1 + 14 + o, 34, fh - 28, state)


def draw_banner(c, W, H, title, sub, state):
    depth = 6
    draw_slab(c, 2, 2, W - depth - 2, H - depth - 2, 12, TILE_FACE, TILE_SIDE,
              depth, light=TILE_LIGHT)
    on = LAMP_HEX.get(state)
    if on:
        draw_lamp(c, 38, (H - depth) / 2 + 2, 14, on, on, True)
    else:
        draw_lamp(c, 38, (H - depth) / 2 + 2, 14, "#3A4450", "#3A4450", False)
    c.create_text(68, (H - depth) / 2 - 9, anchor="w", text=title, fill=INK,
                  font=(FONT_UI, 13, "bold"))
    c.create_text(68, (H - depth) / 2 + 11, anchor="w", text=sub, fill=MUTED,
                  font=(FONT_UI, 10))


def draw_pill(c, W, H, kind, text):
    color = {"ok": GOOD, "warn": WARN, "bad": BAD}.get(kind, MUTED)
    depth = 3
    draw_slab(c, 1, 1, W - depth - 1, H - depth - 1, (H - depth) / 2,
              mix(color, SURFACE, 0.82), mix(color, "#000000", 0.55), depth)
    cy = (H - depth) / 2 + 1
    c.create_oval(14, cy - 4, 22, cy + 4, fill=color, outline="")
    c.create_text(30, cy, anchor="w", text=text, fill=color,
                  font=(FONT_UI, 10, "bold"))


# ─── 3D WIDGETS ───────────────────────────────────────────────────────────────
class Button3D(tk.Canvas):
    """Raised button that sinks when pressed."""

    def __init__(self, master, text, width=120, height=38, color=ACCENT,
                 text_color="#FFFFFF", bg=SURFACE, command=None, depth=5,
                 font=None):
        super().__init__(master, width=width, height=height, bg=bg, bd=0,
                         highlightthickness=0, cursor="hand2")
        self._bw, self._h, self._depth = width, height, depth
        self._text, self._color, self._tc = text, color, text_color
        self._font = font or (FONT_UI, 11, "bold")
        self._command = command
        self._hover = self._down = False
        self.bind("<Enter>", lambda e: self._set(hover=True))
        self.bind("<Leave>", lambda e: self._set(hover=False, down=False))
        self.bind("<ButtonPress-1>", lambda e: self._set(down=True))
        self.bind("<ButtonRelease-1>", self._release)
        self._draw()

    def _set(self, hover=None, down=None):
        if hover is not None:
            self._hover = hover
        if down is not None:
            self._down = down
        self._draw()

    def _release(self, e):
        was_down = self._down
        self._set(down=False)
        if was_down and 0 <= e.x <= self._bw and 0 <= e.y <= self._h and self._command:
            self._command()

    def restyle(self, text=None, color=None, text_color=None):
        if text is not None:
            self._text = text
        if color is not None:
            self._color = color
        if text_color is not None:
            self._tc = text_color
        self._draw()

    def _draw(self):
        self.delete("all")
        draw_button(self, self._bw, self._h, self._depth, self._text,
                    self._color, self._tc, self._font, self._hover, self._down)


class StatusPill(tk.Canvas):
    def __init__(self, master, width=150, height=30, bg=SURFACE):
        super().__init__(master, width=width, height=height, bg=bg, bd=0,
                         highlightthickness=0)
        self._bw, self._h = width, height
        self.set("warn", "Starting")

    def set(self, kind, text):
        self.delete("all")
        draw_pill(self, self._bw, self._h, kind, text)


class CounterTile(tk.Canvas):
    """Lane counter with a signal tower. The face presses in when the count changes."""
    POP = (4, 5, 5, 4, 3, 2, 1, 0)

    def __init__(self, master, name, color, width=190, height=124):
        super().__init__(master, width=width, height=height, bg=SURFACE, bd=0,
                         highlightthickness=0)
        self.lane, self.color = name, color
        self._req_w, self._h = width, height
        self._count = self._state = self._drawn_w = None
        self._tkey = None
        self._pop = 0

    def update_tile(self, count, state, timer=None):
        w = self.winfo_width()
        if w <= 1:
            w = self._req_w
        if self._count is not None and count != self._count:
            self._pop = len(self.POP)
        tkey = (timer["secs_text"], timer["label"], timer["warn"]) if timer else None
        changed = (count != self._count or state != self._state or w != self._drawn_w or tkey != self._tkey)
        self._count, self._state, self._drawn_w = count, state, w
        self._tkey = tkey
        if not changed and not self._pop:
            return
        lift = 0
        if self._pop:
            lift = self.POP[len(self.POP) - self._pop]
            self._pop -= 1
        self.delete("all")
        draw_tile(self, w, self._h, self.lane, self.color, count, state, lift, timer)


class PhaseBanner(tk.Canvas):
    def __init__(self, master, width=410, height=70):
        super().__init__(master, width=width, height=height, bg=SURFACE, bd=0,
                         highlightthickness=0)
        self._req_w, self._h = width, height
        self._last = None

    def update_banner(self, title, sub, state):
        w = self.winfo_width()
        if w <= 1:
            w = self._req_w
        key = (title, sub, state, w)
        if key == self._last:
            return
        self._last = key
        self.delete("all")
        draw_banner(self, w, self._h, title, sub, state)


# ─── ISOMETRIC JUNCTION ───────────────────────────────────────────────────────
class JunctionScene:
    """A small isometric junction. Cars queue at red and flow through on green.

    Everything is flat-shaded polygons: top face, a mid-tone side and a dark
    side, which is all it takes to read as 3D.
    """
    HALF, ROAD, LANE = 11.0, 3.0, 1.5
    STOP, FAR, GAP, SPEED = 3.6, 10.5, 2.8, 5.5
    THICK = 1.2
    MAX_CARS = 6

    GROUND_TOP, GROUND_R, GROUND_L = "#222B35", "#141A20", "#0F1419"
    ROAD_COL, PAINT = "#343F4C", "#8E9BAA"
    POLES = {"North": (3.7, -3.7), "East": (3.7, 3.7),
             "South": (-3.7, 3.7), "West": (-3.7, -3.7)}

    def __init__(self):
        self.cars = {n: [] for n in ROI_NAMES}
        self._t = None
        self.k = 9.0
        self.ox = self.oy = 0.0

    # --- simulation --------------------------------------------------------
    @staticmethod
    def arm_xy(name, t, lane):
        if name == "North":
            return (lane, -t)
        if name == "East":
            return (t, lane)
        if name == "South":
            return (-lane, t)
        return (-t, -lane)

    def step(self, counts, states):
        now = time.perf_counter()
        dt = 0.05 if self._t is None else min(0.1, now - self._t)
        self._t = now
        for name in ROI_NAMES:
            cars = self.cars[name]
            n = min(int(counts.get(name, 0)), self.MAX_CARS)
            while len(cars) < n:
                cars.append(max([self.FAR] + [c + self.GAP for c in cars]))
            while len(cars) > n:
                cars.remove(max(cars))
            cars.sort()
            green = states.get(name) == "green"
            prev = None
            out = []
            for t in cars:
                committed = t <= self.STOP - 0.2          # already past the stop line
                if green or committed:
                    nt = t - self.SPEED * dt
                    if prev is not None and prev > self.STOP - 0.2:
                        nt = max(nt, prev + self.GAP)
                else:
                    floor = self.STOP + 1.3
                    if prev is not None and prev > self.STOP - 0.2:
                        floor = prev + self.GAP
                    nt = max(t - self.SPEED * dt, floor)
                if nt < -self.FAR:                        # left the scene; re-enter far away
                    nt = max([self.FAR + 0.5] + [c + self.GAP for c in out])
                out.append(nt)
                prev = nt
            self.cars[name] = sorted(out)

    # --- projection --------------------------------------------------------
    def P(self, x, y, z=0.0):
        return (self.ox + (x - y) * self.k * 0.866,
                self.oy + (x + y) * self.k * 0.5 - z * self.k)

    def _poly(self, c, pts, fill):
        flat = []
        for p in pts:
            flat += self.P(*p)
        c.create_polygon(flat, fill=fill, outline="")

    def _quad_flat(self, c, x0, x1, y0, y1, fill, z=0.0):
        self._poly(c, [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)], fill)

    def _box(self, c, x0, x1, y0, y1, z0, z1, top, right, left):
        self._poly(c, [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)], left)
        self._poly(c, [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)], right)
        self._poly(c, [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)], top)

    # --- drawing -----------------------------------------------------------
    def draw(self, c, w, h, states, timers=None):
        H, R, T = self.HALF, self.ROAD, self.THICK
        self.k = min(w * 0.5 / 19.8, h * 0.5 / (11.0 + (22.0 + T) / 2 + 2.2))
        self.ox = w / 2.0
        self.oy = (h - (22.0 + T) * self.k) / 2.0 + 11.0 * self.k

        # ground slab with visible thickness
        self._poly(c, [(H, -H, 0), (H, H, 0), (H, H, -T), (H, -H, -T)], self.GROUND_R)
        self._poly(c, [(-H, H, 0), (H, H, 0), (H, H, -T), (-H, H, -T)], self.GROUND_L)
        self._quad_flat(c, -H, H, -H, H, self.GROUND_TOP)

        # roads and the junction box
        self._quad_flat(c, -R, R, -H, H, self.ROAD_COL)
        self._quad_flat(c, -H, H, -R, R, self.ROAD_COL)

        # centre dashes
        d = 4.4
        while d < H - 0.6:
            for s in (-1, 1):
                self._quad_flat(c, -0.08, 0.08, s * d, s * (d + 1.3), self.PAINT)
                self._quad_flat(c, s * d, s * (d + 1.3), -0.08, 0.08, self.PAINT)
            d += 2.4

        # stop lines take the colour of that approach's signal
        def line_col(name):
            return LAMP_HEX.get(states.get(name), "#C9D2DC")
        S, L = self.STOP, 0.3
        self._quad_flat(c, 0, R, -S - L, -S, line_col("North"), 0.01)
        self._quad_flat(c, S, S + L, 0, R, line_col("East"), 0.01)
        self._quad_flat(c, -R, 0, S, S + L, line_col("South"), 0.01)
        self._quad_flat(c, -S - L, -S, -R, 0, line_col("West"), 0.01)

        # cars and signal poles, painted back to front
        items = []
        for name in ROI_NAMES:
            col = ROI_HEX[name]
            for t in self.cars[name]:
                px, py = self.arm_xy(name, t, self.LANE)
                items.append((px + py, "car", name, px, py, col))
            px, py = self.POLES[name]
            items.append((px + py + 0.01, "pole", name, px, py, None))
        items.sort(key=lambda i: i[0])
        for _, kind, name, px, py, col in items:
            if kind == "car":
                self._car(c, name, px, py, col)
            else:
                self._pole(c, px, py, states.get(name, "off"), (timers or {}).get(name))

        # compass chips
        for name, (lx, ly) in (("North", (0, -H - 1.6)), ("East", (H + 1.6, 0)),
                               ("South", (0, H + 1.6)), ("West", (-H - 1.6, 0))):
            sx, sy = self.P(lx, ly)
            col = ROI_HEX[name]
            draw_slab(c, sx - 9, sy - 9, sx + 9, sy + 9, 4, col, shade(col, 0.5), 3)
            c.create_text(sx, sy, text=name[0], fill="#0B0F14",
                          font=(FONT_UI, 9, "bold"))

    def _car(self, c, name, px, py, col):
        along_x = name in ("East", "West")
        hl, hw = 1.1, 0.6
        x0, x1 = (px - hl, px + hl) if along_x else (px - hw, px + hw)
        y0, y1 = (py - hw, py + hw) if along_x else (py - hl, py + hl)
        self._quad_flat(c, x0 - 0.15, x1 + 0.15, y0 - 0.15, y1 + 0.15, "#1A2128", 0.01)
        self._box(c, x0, x1, y0, y1, 0.25, 1.0, col, shade(col, 0.76), shade(col, 0.58))
        if along_x:
            cx0, cx1, cy0, cy1 = x0 + 0.45, x1 - 0.45, y0 + 0.1, y1 - 0.1
        else:
            cx0, cx1, cy0, cy1 = x0 + 0.1, x1 - 0.1, y0 + 0.45, y1 - 0.45
        self._box(c, cx0, cx1, cy0, cy1, 1.0, 1.6, shade(col, 0.92), "#1E2D3D", "#16222F")

    def _pole(self, c, px, py, state, info=None):
        bx, by = self.P(px, py, 0)
        tx, ty = self.P(px, py, 5.4)
        c.create_line(bx, by, tx, ty + 34, fill="#5A6572", width=3)
        draw_signal(c, tx - 8, ty - 4, 16, 42, state, depth=2)
        if info:
            draw_pole_timer(c, tx, ty + 52, info)


class JunctionView(tk.Canvas):
    def __init__(self, master, width=410, height=236):
        super().__init__(master, width=width, height=height, bg=SURFACE, bd=0,
                         highlightthickness=0)
        self._req_w, self._h = width, height
        self.scene = JunctionScene()

    def update_view(self, counts, states, timers=None, sim_states=None):
        w = self.winfo_width()
        if w <= 1:
            w = self._req_w
        self.scene.step(counts, sim_states or states)
        self.delete("all")
        self.scene.draw(self, w, self._h, states, timers)


# ─── 3D JUNCTION (baked photoreal scene + live cars, signals and labels) ──────
SCENE3D_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scene3d")


def _find_font(names, size):
    from PIL import ImageFont
    for n in names:
        try:
            return ImageFont.truetype(n, size)
        except Exception:
            continue
    return ImageFont.load_default()


_UI_FONTS = ("segoeuib.ttf", "SegoeUI-Bold.ttf", "DejaVuSans-Bold.ttf", "Arial Bold.ttf", "arialbd.ttf")
_NUM_FONTS = ("bahnschrift.ttf", "segoeuib.ttf", "DejaVuSans-Bold.ttf", "arialbd.ttf")


class Scene3D:
    """Interactive 3D junction. A photoreal render of the intersection (four camera angles,
    baked offline by bake_3d.py) is combined at run time with live cars, signal light and
    labels. You can pan, zoom and rotate between the angles."""

    GAP, VMAX, ACC, BRAKE, DECEL = 5.8, 9.5, 3.2, 7.0, 3.4
    CAR_HALF = 2.4
    APPROACH_HEADING = {"North": "S", "East": "W", "South": "N", "West": "E"}
    ZOOM_MAX, ROT_TIME = 3.4, 0.55

    def __init__(self, folder=SCENE3D_DIR):
        self.ok, self.error = False, ""
        self.views, self.vi = [], 0
        self.zoom, self.pan = 1.0, [0.0, 0.0]
        self.trans = None
        self.cars = {n: [] for n in ROI_NAMES}
        self._next_id = 1
        self._snap = True
        self._sprites, self._glow, self._chip, self._ui_tiles = {}, {}, {}, {}
        self._ow = self._oh = 0
        self._fp = None
        self.buttons = []
        self.hint = 8.0
        try:
            self._load_root(folder)
            self._view(0)
            self.ok = True
        except Exception as e:           # missing / incomplete assets
            self.error = str(e)

    # ----------------------------------------------------------------- loading
    def _load_root(self, folder):
        self.folder = folder
        self.meta = json.load(open(os.path.join(folder, "meta.json")))
        self.heads = json.load(open(os.path.join(folder, "heads.json")))
        self.C = np.array([self.meta["center"][0], 0.0, self.meta["center"][1]])
        self.stop = self.meta["stop"]
        self.lanes = self.meta["lanes"]
        self.arms = {}
        for name, a in self.meta["arms"].items():
            dx, dz = a["dir"]
            self.arms[name] = dict(d=np.array([dx, dz], float), l=np.array([dz, -dx], float), L=a["length"])
        self.types = self.meta["car_types"]
        self.defw, self.defh = self.meta.get("default_window", [1600, 1000])
        self.view_defs = self.meta["views"]
        self.vis_len = {n: a["L"] for n, a in self.arms.items()}
        self._update_caps()

    def _view(self, i):
        while len(self.views) < len(self.view_defs):
            self.views.append(None)
        v = self.views[i]
        if v is not None:
            return v
        d = self.view_defs[i]
        folder = os.path.join(self.folder, d["id"])
        vm = json.load(open(os.path.join(folder, "view.json")))
        eye = np.array(vm["eye"], float); tgt = np.array(vm["target"], float)
        f = tgt - eye; f /= np.linalg.norm(f)
        r = np.cross(f, [0, 1, 0]); r /= np.linalg.norm(r)
        dep = np.load(os.path.join(folder, "depth.npz"))["d"].astype(np.float32)
        v = dict(id=d["id"], name=d["name"], folder=folder, FW=vm["frame"][0], FH=vm["frame"][1],
                 fpx=vm["fpx"], eye=eye, f=f, r=r, u=np.cross(r, f),
                 bg=Image.open(os.path.join(folder, "bg.png")).convert("RGB"),
                 dep=Image.fromarray(dep, "F"),
                 cars_meta=json.load(open(os.path.join(folder, "cars.json"))), vis={})
        self.views[i] = v
        return v

    def _update_caps(self):
        self.cap = {}
        for n in self.arms:
            rows = int((self.vis_len[n] - self.CAR_HALF - (self.stop + self.CAR_HALF)) / self.GAP) + 1
            self.cap[n] = max(2, rows * 2)

    @staticmethod
    def _proj(v, P):
        P = np.atleast_2d(np.asarray(P, float))
        rel = P - v["eye"]
        xe, ye, d = rel @ v["r"], rel @ v["u"], rel @ v["f"]
        return v["FW"] / 2 + v["fpx"] * xe / d, v["FH"] / 2 - v["fpx"] * ye / d, d

    def _measure_visible(self, v, ow, oh):
        """How far along each road a car still sits inside the default window of this view."""
        key = (ow, oh)
        if key in v["vis"]:
            return v["vis"][key]
        k0 = self.k0
        wb, hb = ow / k0, oh / k0
        x0, y0 = v["FW"] / 2 - wb / 2, v["FH"] / 2 - hb / 2
        out = {}
        for n, a in self.arms.items():
            best = self.stop + 4.0
            s = self.stop + 4.0
            while s < a["L"]:
                inside = True
                for lane in (0, 1):
                    sx, sy, d = self._proj(v, self.world(n, s + 2.6, lane))
                    px, py = (sx[0] - x0) * k0, (sy[0] - y0) * k0
                    if not (26 <= px <= ow - 26 and 30 <= py <= oh - 8):
                        inside = False
                        break
                if not inside:
                    break
                best = s
                s += 1.0
            out[n] = best + 2.6
        v["vis"][key] = out
        return out

    # -------------------------------------------------------- view interaction
    def _limits(self, v, ow, oh):
        zmin = max(ow / (self.k0 * v["FW"]), oh / (self.k0 * v["FH"]))
        return zmin * 1.001, self.ZOOM_MAX

    def _window(self, v, ow, oh):
        zmin, zmax = self._limits(v, ow, oh)
        self.zoom = min(max(self.zoom, zmin), zmax)
        k = self.k0 * self.zoom
        wb, hb = ow / k, oh / k
        FW, FH = v["FW"], v["FH"]
        wb, hb = min(wb, FW), min(hb, FH)
        x0 = max(0.0, min(FW / 2 + self.pan[0] - wb / 2, FW - wb))        # never outside the picture
        y0 = max(0.0, min(FH / 2 + self.pan[1] - hb / 2, FH - hb))
        self.pan = [x0 + wb / 2 - FW / 2, y0 + hb / 2 - FH / 2]
        return k, x0, y0, wb, hb

    def pan_by(self, dx, dy):
        """Drag the scene with the mouse (screen pixels)."""
        if self._fp:
            k = self._fp["k"]
            self.pan[0] -= dx / k
            self.pan[1] -= dy / k

    def zoom_by(self, factor, sx=None, sy=None):
        """Zoom about a screen point so the spot under the cursor stays put."""
        if not self._fp:
            return
        fp = self._fp
        ow, oh = self._ow, self._oh
        sx = ow / 2 if sx is None else sx
        sy = oh / 2 if sy is None else sy
        k_old = fp["k"]
        bx, by = fp["x0"] + sx / k_old, fp["y0"] + sy / k_old
        v = self._view(self.vi)
        zmin, zmax = self._limits(v, ow, oh)
        self.zoom = min(max(self.zoom * factor, zmin), zmax)
        k_new = self.k0 * self.zoom
        x0n, y0n = bx - sx / k_new, by - sy / k_new
        wb, hb = ow / k_new, oh / k_new
        self.pan = [x0n + wb / 2 - v["FW"] / 2, y0n + hb / 2 - v["FH"] / 2]

    def rotate(self, step):
        if self.trans or not self.ok or len(self.view_defs) < 2:
            return
        new = (self.vi + step) % len(self.view_defs)
        self._view(new)
        self.trans = dict(a=self.vi, b=new, t=0.0)
        self.pan = [0.0, 0.0]
        self._activate(new)

    def reset_view(self):
        self.zoom, self.pan = 1.0, [0.0, 0.0]

    def _activate(self, vi):
        """Use this view's visible road length for how many cars fit."""
        if self._ow:
            self.vis_len = dict(self._measure_visible(self._view(vi), self._ow, self._oh))
            self._update_caps()

    def hit(self, x, y):
        for name, (x0, y0, x1, y1) in self.buttons:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return name
        return None

    def act(self, name):
        if name == "rotl":
            self.rotate(-1)
        elif name == "rotr":
            self.rotate(1)
        elif name == "zin":
            self.zoom_by(1.35)
        elif name == "zout":
            self.zoom_by(1 / 1.35)
        elif name == "reset":
            self.reset_view()

    # -------------------------------------------------------------- simulation
    def world(self, appr, s, lane):
        a = self.arms[appr]
        off = self.lanes[lane]
        x = self.C[0] + a["d"][0] * s + a["l"][0] * off
        z = self.C[2] + a["d"][1] * s + a["l"][1] * off
        return np.array([x, 0.0, z])

    @staticmethod
    def _hash(n):
        return (n * 2654435761) & 0xFFFFFFFF

    def _new_car(self, appr, s, lane):
        cid = self._next_id; self._next_id += 1
        h = self._hash(cid + 7 * len(appr))
        if h % 100 < 15:
            typ = "gt1"
        else:
            toys = [t for t in self.types if t.startswith("toy_")]
            typ = toys[(h >> 8) % len(toys)]
        return dict(id=cid, s=s, lane=lane, v=self.VMAX * 0.5, type=typ, alpha=1.0, leaving=False)

    def reset(self):
        self.cars = {n: [] for n in ROI_NAMES}
        self._snap = True

    def step(self, counts, states, dt):
        """Keep the 3D queue still; only count changes add or remove cars.

        The dashboard visualizes the observed queue. It does not assume that a
        vehicle has departed merely because its signal turned green.
        """
        for appr in ROI_NAMES:
            n = min(int(counts.get(appr, 0)), self.cap[appr])
            cars = self.cars[appr]
            while len(cars) < n:
                k = len(cars)
                lane, row = k % 2, k // 2
                c = self._new_car(appr, self.stop + self.CAR_HALF + row * self.GAP, lane)
                c["v"] = 0.0
                cars.append(c)
            while len(cars) > n:
                cars.pop()
            for car in cars:
                car["v"] = 0.0
                car["alpha"] = 1.0
                car["leaving"] = False
        self._snap = False

    # ----------------------------------------------------------------- sprites
    def _sprite(self, v, name, scale):
        q = max(4, int(round(scale * 40)))
        key = (v["id"], name, q)
        sp = self._sprites.get(key)
        if sp is not None:
            return sp
        if len(self._sprites) > 900:
            self._sprites.clear()
        folder = os.path.join(v["folder"], "cars")
        bkey = (v["id"], name, 0)
        base = self._sprites.get(bkey)
        if base is None:
            rgba = Image.open(os.path.join(folder, name + ".png")).convert("RGBA")
            sh = Image.open(os.path.join(folder, name + "_sh.png")).convert("L")
            dr = np.load(os.path.join(folder, name + "_d.npy")).astype(np.float32)
            base = (rgba, sh, dr)
            self._sprites[bkey] = base
        rgba, sh, dr = base
        s = q / 40.0
        w, h = max(2, int(round(rgba.width * s))), max(2, int(round(rgba.height * s)))
        a = np.asarray(rgba.resize((w, h), Image.BILINEAR), np.float32)
        sp = dict(rgb=a[:, :, :3], a=a[:, :, 3] / 255.0,
                  sh=np.asarray(sh.resize((w, h), Image.BILINEAR), np.float32) / 255.0,
                  d=np.asarray(Image.fromarray(dr, "F").resize((w, h), Image.NEAREST), np.float32), s=s)
        self._sprites[key] = sp
        return sp

    # --------------------------------------------------------------------- UI
    def _glow_tile(self, color, radius):
        key = (color, radius)
        t = self._glow.get(key)
        if t is None:
            R = int(radius * 3)
            yy, xx = np.mgrid[-R:R + 1, -R:R + 1].astype(np.float32)
            rr_ = np.sqrt(xx * xx + yy * yy) / max(radius, 1)
            core = np.exp(-(rr_ * 1.7) ** 2)
            halo = np.exp(-rr_ * 1.25) * 0.55
            inten = (core * 1.6 + halo)[:, :, None]
            col = np.array(_rgb(color), np.float32)[None, None, :] / 255.0
            white = np.array([1, 1, 1], np.float32)[None, None, :]
            t = (col * (0.9 + 0.1 * core[:, :, None]) + white * core[:, :, None] * 0.55) * inten * 160.0
            self._glow[key] = t
        return t

    def _chip_img(self, name, count, state, shown, info=None):
        key = (name, count, state, shown, self._ow // 200,
               info["secs_text"] if info else None, info["warn"] if info else None)
        im = self._chip.get(key)
        if im is not None:
            return im
        if len(self._chip) > 600:
            self._chip.clear()
        im = make_lane_chip(name, ROI_HEX[name], count, shown, state, info, self._ow)
        self._chip[key] = im
        return im

    def _button_tile(self, name, size):
        key = (name, size)
        t = self._ui_tiles.get(key)
        if t is not None:
            return t
        from PIL import ImageDraw
        S = 4
        W = size * S
        im = Image.new("RGBA", (W, W), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle((0, 0, W - 1, W - 1), radius=W * 0.28, fill=_rgb("#0E1217") + (215,),
                            outline=_rgb("#33404E") + (255,), width=S)
        c, u = W / 2, W * 0.2
        ink = _rgb(INK) + (255,)
        if name == "rotl":
            d.polygon([(c - u * 0.9, c), (c + u * 0.8, c - u * 1.15), (c + u * 0.8, c + u * 1.15)], fill=ink)
        elif name == "rotr":
            d.polygon([(c + u * 0.9, c), (c - u * 0.8, c - u * 1.15), (c - u * 0.8, c + u * 1.15)], fill=ink)
        elif name in ("zin", "zout"):
            d.rounded_rectangle((c - u * 1.2, c - u * 0.18, c + u * 1.2, c + u * 0.18), radius=S, fill=ink)
            if name == "zin":
                d.rounded_rectangle((c - u * 0.18, c - u * 1.2, c + u * 0.18, c + u * 1.2), radius=S, fill=ink)
        else:                                            # reset: target ring
            d.ellipse((c - u * 1.15, c - u * 1.15, c + u * 1.15, c + u * 1.15), outline=ink, width=int(S * 1.6))
            d.ellipse((c - u * 0.28, c - u * 0.28, c + u * 0.28, c + u * 0.28), fill=_rgb(ACCENT) + (255,))
        t = im.resize((size, size), Image.LANCZOS)
        self._ui_tiles[key] = t
        return t

    def _text_chip(self, text):
        key = ("txt", text, self._ow // 300)
        t = self._ui_tiles.get(key)
        if t is not None:
            return t
        from PIL import ImageDraw
        S = 3
        f = _find_font(_UI_FONTS, int(11 * S * max(0.9, min(1.2, self._ow / 800.0))))
        tmp = ImageDraw.Draw(Image.new("RGBA", (4, 4)))
        bb = tmp.textbbox((0, 0), text, font=f)
        w, h = bb[2] - bb[0] + 26 * S, bb[3] - bb[1] + 14 * S
        im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle((0, 0, w - 1, h - 1), radius=h * 0.45, fill=_rgb("#0E1217") + (215,),
                            outline=_rgb("#33404E") + (255,), width=S)
        d.text((w / 2, h / 2 - 1), text, font=f, fill=_rgb(INK) + (255,), anchor="mm")
        t = im.resize((w // S, h // S), Image.LANCZOS)
        self._ui_tiles[key] = t
        return t

    def _draw_controls(self, out, ow, oh, vname):
        size = int(max(30, min(40, ow / 20)))
        gap, m = 6, 14
        x = ow - m - (size * 5 + gap * 4)
        y = oh - m - size
        self.buttons = []
        for name in ("rotl", "rotr", "zout", "zin", "reset"):
            out.paste(self._button_tile(name, size), (x, y), self._button_tile(name, size))
            self.buttons.append((name, (x, y, x + size, y + size)))
            x += size + gap
        chip = self._text_chip(f"{vname} view  -  {self.zoom:.1f}x")
        out.paste(chip, (m, oh - m - chip.height), chip)
        if self.hint > 0:
            h = self._text_chip("Drag to move  |  Scroll to zoom  |  Right-drag or the arrows to rotate")
            out.paste(h, ((ow - h.width) // 2, m), h)

    # ------------------------------------------------------------------ render
    def _frame(self, v, ow, oh, counts, states, dt, base=None):
        """Composite one camera view (background, light strips, cars, lamp glow)."""
        from PIL import ImageDraw, ImageFilter
        k, x0, y0, wb, hb = self._window(v, ow, oh)
        self._fp = dict(k=k, x0=x0, y0=y0)
        box = (max(0.0, x0), max(0.0, y0), min(float(v["FW"]), x0 + wb), min(float(v["FH"]), y0 + hb))
        bgi = v["bg"].resize((ow, oh), Image.BICUBIC, box=box, reducing_gap=2.0)
        frame = np.asarray(bgi, np.float32).copy()
        depth_o = np.asarray(v["dep"].resize((ow, oh), Image.NEAREST, box=box), np.float32)
        H, W = oh, ow

        def to_screen(P):
            sx, sy, d = self._proj(v, P)
            return (sx - x0) * k, (sy - y0) * k, d

        add = Image.new("RGB", (W, H), (0, 0, 0))
        ad = ImageDraw.Draw(add)
        for appr in ROI_NAMES:
            col = LAMP_HEX.get(states.get(appr, "off"))
            if not col:
                continue
            a = self.arms[appr]
            s0, s1 = self.stop + 0.05, self.stop + 0.75
            quad = [self.C + np.array([a["d"][0] * s + a["l"][0] * o, 0.02, a["d"][1] * s + a["l"][1] * o])
                    for s, o in ((s0, 0.3), (s1, 0.3), (s1, 8.4), (s0, 8.4))]
            sx, sy, _ = to_screen(np.array(quad))
            c = _rgb(col)
            ad.polygon(list(zip(sx.tolist(), sy.tolist())), fill=(int(c[0] * .75), int(c[1] * .75), int(c[2] * .75)))
        glow = add.filter(ImageFilter.GaussianBlur(max(2.0, W / 220.0)))
        frame += np.asarray(add, np.float32) * 0.8 + np.asarray(glow, np.float32) * 1.1

        items = []
        for appr in ROI_NAMES:
            hd = self.APPROACH_HEADING[appr]
            for c in self.cars[appr]:
                sx, sy, d = to_screen(self.world(appr, c["s"], c["lane"]))
                items.append((float(d[0]), hd, c, float(sx[0]), float(sy[0])))
        items.sort(key=lambda t: -t[0])
        for d, hd, c, sx, sy in items:
            name = f"{c['type']}_{hd}"
            cm = v["cars_meta"][name]
            sc_ = cm["d0"] / d * k
            sp = self._sprite(v, name, sc_)
            ax = int(round(sx + cm["ox"] * sc_)); ay = int(round(sy + cm["oy"] * sc_))
            h, w = sp["a"].shape
            xa, ya = max(0, ax), max(0, ay)
            xb, yb = min(W, ax + w), min(H, ay + h)
            if xb <= xa or yb <= ya:
                continue
            sl = (slice(ya - ay, yb - ay), slice(xa - ax, xb - ax))
            reg = (slice(ya, yb), slice(xa, xb))
            frame[reg] *= (1.0 - sp["sh"][sl] * c["alpha"])[:, :, None]
            vis = (depth_o[reg] > d + sp["d"][sl] - 0.25).astype(np.float32)
            al = sp["a"][sl] * vis * c["alpha"]
            frame[reg] = frame[reg] * (1 - al[:, :, None]) + sp["rgb"][sl] * al[:, :, None]

        lamp_of = {"red": "R", "yellow": "Y", "green": "G"}
        for h in self.heads:
            st = states.get(h["approach"], "off")
            key = lamp_of.get(st)
            if not key or key not in h["lamps"]:
                continue
            p = np.array(h["lamps"][key])
            sx, sy, d = to_screen(p)
            fa = self.arms[h["approach"]]["d"]
            face = np.array([fa[0], 0, fa[1]], float)
            toward = (v["eye"] - p) / np.linalg.norm(v["eye"] - p)
            vis = 0.35 + 0.65 * max(0.0, float(face @ toward))
            rad = max(4, int(round(max(6.0, h["r"] * v["fpx"] * k / float(d[0]) * 5.5) * (W / 800.0) ** 0.5)))
            tile = self._glow_tile(LAMP_HEX[st], min(rad, 60)) * vis
            th, tw = tile.shape[:2]
            gx, gy = int(sx[0]) - tw // 2, int(sy[0]) - th // 2
            xa, ya, xb, yb = max(0, gx), max(0, gy), min(W, gx + tw), min(H, gy + th)
            if xb > xa and yb > ya:
                frame[ya:yb, xa:xb] += tile[ya - gy:yb - gy, xa - gx:xb - gx]
        return Image.fromarray(np.clip(frame * self.vig, 0, 255).astype(np.uint8)), to_screen

    def render(self, ow, oh, counts, states, dt, labels=True, timers=None, sim_states=None):
        """Returns an RGB PIL image of size (ow, oh)."""
        from PIL import ImageDraw
        if (ow, oh) != (self._ow, self._oh):
            self._ow, self._oh = ow, oh
            self.k0 = max(ow / self.defw, oh / self.defh)
            yy, xx = np.mgrid[0:oh, 0:ow].astype(np.float32)
            rr_ = np.sqrt(((xx - ow / 2) / (ow / 2)) ** 2 + ((yy - oh / 2) / (oh / 2)) ** 2)
            self.vig = (1 - self.meta.get("vignette", 0.25) * np.clip(rr_ - 0.55, 0, 1) ** 2)[:, :, None].astype(np.float32)
            self._glow.clear(); self._chip.clear(); self._ui_tiles.clear()
            self._activate(self.trans["b"] if self.trans else self.vi)
        if self.hint > 0:
            self.hint -= dt
        self.step(counts, sim_states or states, dt)
        if self.trans:
            self.trans["t"] += dt / self.ROT_TIME
            t = min(1.0, self.trans["t"])
            a, _ = self._frame(self._view(self.trans["a"]), ow, oh, counts, states, dt)
            b, to_screen = self._frame(self._view(self.trans["b"]), ow, oh, counts, states, dt)
            e = t * t * (3 - 2 * t)
            out = Image.blend(a, b, e)
            vname = self._view(self.trans["b"])["name"]
            cur = self._view(self.trans["b"])
            if t >= 1.0:
                self.vi = self.trans["b"]
                self.trans = None
        else:
            cur = self._view(self.vi)
            out, to_screen = self._frame(cur, ow, oh, counts, states, dt)
            vname = cur["name"]
        if labels:
            dr = ImageDraw.Draw(out)
            for appr in ROI_NAMES:
                a = self.arms[appr]
                n = int(counts.get(appr, 0))
                shown = min(n, self.cap[appr])
                base = self.C + np.array([a["d"][0] * (self.stop + 2.0) + a["l"][0] * 10.8, 0.0,
                                          a["d"][1] * (self.stop + 2.0) + a["l"][1] * 10.8])
                top = base + np.array([0, 7.5, 0])
                bx, by, _ = to_screen(base); tx, ty, _ = to_screen(top)
                dr.line([(bx[0], by[0]), (tx[0], ty[0])], fill=_rgb(ROI_HEX[appr]), width=2)
                chip = self._chip_img(appr, n, states.get(appr, "off"), shown, (timers or {}).get(appr))
                out.paste(chip, (int(tx[0] - chip.width / 2), int(ty[0] - chip.height + 4)), chip)
        self._draw_controls(out, ow, oh, vname)
        return out


def lane_states(controller_state):
    """Map the ESP32 phase to a signal colour per road ('off' when unknown)."""
    if controller_state == "ALL_RED":
        return {n: "red" for n in ROI_NAMES}
    states = {n: "off" for n in ROI_NAMES}
    table = {
        "PHASE_A_GREEN":  ("North", "South", "green", "East", "West", "red"),
        "PHASE_A_YELLOW": ("North", "South", "yellow", "East", "West", "red"),
        "PHASE_B_GREEN":  ("East", "West", "green", "North", "South", "red"),
        "PHASE_B_YELLOW": ("East", "West", "yellow", "North", "South", "red"),
    }
    if controller_state in table:
        a, b, s1, c, d, s2 = table[controller_state]
        states[a] = states[b] = s1
        states[c] = states[d] = s2
    return states




# ─── USER INTERFACE ───────────────────────────────────────────────────────────
class TrafficApp(ctk.CTk):
    def __init__(self):
        super().__init__()

        ctk.set_appearance_mode("Dark")
        ctk.set_default_color_theme("blue")
        self.title("TrafficAI — Adaptive Signal Dashboard")
        self.geometry("1360x840")
        self.minsize(1180, 740)
        self.configure(fg_color=BG)

        self.settings = self.load_settings()
        self.engine = TrafficEngine(self.settings)

        self.is_drawing_roi = False
        self.active_drawing_lane = None
        self.drag_start = None
        self.drag_current = None
        self.view_mode = "Live View"
        self.tk_image_ref = None
        self._tick = 0
        self._p3 = None
        self._rot_acc = 0
        self.scene3d = None
        self._last_t = time.perf_counter()
        self._demo = {"counts": {n: 3 for n in ROI_NAMES}, "next": 0.0, "t0": time.perf_counter()}
        self.phase_timer = PhaseTimer()
        self.demo_cycle = DemoCycle()
        self.emergency_lane = None
        self.buzzer = EmergencyBuzzer()

        self.setup_ui()

        self.after(300, self.auto_start_camera)
        self.after(50, self.gui_refresh_loop)
        self.after(1000, self._emergency_heartbeat)

    def load_settings(self):
        cfg = DEFAULT_SETTINGS.copy()
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, "r") as f:
                    cfg.update(json.load(f))
            except Exception as e:
                print(f"[WARN] Could not load settings: {e}")
        return cfg

    def save_settings(self):
        try:
            with open(CONFIG_FILE, "w") as f:
                json.dump(self.settings, f, indent=2)
        except Exception as e:
            print(f"[ERROR] Save settings failed: {e}")

    # ─── LAYOUT ───────────────────────────────────────────────────────────────
    def card(self, master, **kw):
        return ctk.CTkFrame(master, corner_radius=14, fg_color=SURFACE,
                            border_width=1, border_color=EDGE, **kw)

    def setup_ui(self):
        # Header
        header = ctk.CTkFrame(self, height=64, corner_radius=0, fg_color=SURFACE)
        header.pack(fill="x", side="top")
        header.pack_propagate(False)
        ctk.CTkFrame(self, height=1, corner_radius=0, fg_color=EDGE).pack(fill="x")

        logo = tk.Canvas(header, width=46, height=52, bg=SURFACE, bd=0, highlightthickness=0)
        draw_signal(logo, 8, 4, 28, 42, "green", depth=4)
        logo.pack(side="left", padx=(18, 8), pady=6)

        titles = ctk.CTkFrame(header, fg_color="transparent")
        titles.pack(side="left")
        ctk.CTkLabel(titles, text="TrafficAI", text_color=INK,
                     font=ctk.CTkFont(family=FONT_NUM, size=22, weight="bold")
                     ).pack(anchor="w", pady=(10, 0))
        ctk.CTkLabel(titles, text="Adaptive signal control", text_color=MUTED,
                     font=ctk.CTkFont(family=FONT_UI, size=11)).pack(anchor="w")

        self.status_pill = StatusPill(header, width=150, height=30)
        self.status_pill.pack(side="left", padx=24, pady=17)

        self.fps_lbl = ctk.CTkLabel(header, text="0 fps", text_color=MUTED,
                                    font=ctk.CTkFont(family=FONT_NUM, size=14, weight="bold"))
        self.fps_lbl.pack(side="right", padx=22)

        # Bottom bar (packed before the body so it keeps its space)
        bottom = ctk.CTkFrame(self, height=68, corner_radius=0, fg_color=SURFACE)
        bottom.pack(fill="x", side="bottom")
        bottom.pack_propagate(False)
        ctk.CTkFrame(self, height=1, corner_radius=0, fg_color=EDGE).pack(fill="x", side="bottom")

        body = ctk.CTkFrame(self, fg_color="transparent")
        body.pack(fill="both", expand=True, padx=14, pady=12)

        # Left: video
        left = self.card(body)
        left.pack(side="left", fill="both", expand=True, padx=(0, 10))

        bar = ctk.CTkFrame(left, fg_color="transparent")
        bar.pack(fill="x", padx=16, pady=(12, 4))
        self.view_title = ctk.CTkLabel(bar, text="Live camera", text_color=INK,
                                       font=ctk.CTkFont(family=FONT_UI, size=15, weight="bold"))
        self.view_title.pack(side="left")
        self.mode_btn = ctk.CTkSegmentedButton(
            bar, values=["Live View", "Mask View", "3D Junction"], command=self.set_view_mode,
            fg_color=BG, selected_color=ACCENT, selected_hover_color=ACCENT_HI,
            unselected_color=RAISED, unselected_hover_color=EDGE, text_color=INK,
            font=ctk.CTkFont(family=FONT_UI, size=12))
        self.mode_btn.set("Live View")
        self.mode_btn.pack(side="right")

        self.canvas_w, self.canvas_h = 680, 440
        self.canvas = ctk.CTkCanvas(left, width=self.canvas_w, height=self.canvas_h,
                                    bg="#080B0F", highlightthickness=0, cursor="cross")
        self.canvas.pack(fill="both", expand=True, padx=16, pady=6)
        self.canvas.bind("<ButtonPress-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)
        self.canvas.bind("<Enter>", lambda e: self.canvas.focus_set())   # so the scroll wheel reaches the canvas
        self.canvas.bind("<ButtonPress-3>", self.on_press_r)          # right-drag rotates the 3D view
        self.canvas.bind("<B3-Motion>", self.on_drag_r)
        self.canvas.bind("<MouseWheel>", self.on_wheel)               # scroll zooms the 3D view
        self.canvas.bind("<Button-4>", lambda e: self.on_wheel(e, 120))
        self.canvas.bind("<Button-5>", lambda e: self.on_wheel(e, -120))
        self.canvas.bind("<Double-Button-1>", self.on_double)

        lane_bar = ctk.CTkFrame(left, fg_color="transparent")
        lane_bar.pack(fill="x", padx=16, pady=(4, 12))
        ctk.CTkLabel(lane_bar, text="Lane areas", text_color=MUTED,
                     font=ctk.CTkFont(family=FONT_UI, size=12, weight="bold")
                     ).pack(side="left", padx=(0, 10))
        self.lane_btns = {}
        for name in ROI_NAMES:
            b = Button3D(lane_bar, name, width=84, height=36, color=ROI_HEX[name],
                         text_color="#0B0F14", bg=SURFACE,
                         command=lambda n=name: self.start_drawing_lane(n))
            b.pack(side="left", padx=4)
            self.lane_btns[name] = b
        Button3D(lane_bar, "Save lanes", width=112, height=36, color=ACCENT,
                 bg=SURFACE, command=self.save_lanes_action).pack(side="right")

        # Right: tabs
        right = self.card(body, width=450)
        right.pack(side="right", fill="y")
        right.pack_propagate(False)

        tabs = ctk.CTkTabview(
            right, fg_color=SURFACE, corner_radius=10,
            segmented_button_fg_color=BG, segmented_button_selected_color=ACCENT,
            segmented_button_selected_hover_color=ACCENT_HI,
            segmented_button_unselected_color=RAISED,
            segmented_button_unselected_hover_color=EDGE, text_color=INK)
        tabs.pack(fill="both", expand=True, padx=8, pady=8)
        live = tabs.add("Live")
        tune = tabs.add("Settings")
        manual_tab = tabs.add("Manual")

        self.junction = JunctionView(live, width=410, height=236)
        self.junction.pack(fill="x", pady=(2, 6))

        grid = ctk.CTkFrame(live, fg_color="transparent")
        grid.pack(fill="x")
        grid.columnconfigure((0, 1), weight=1, uniform="tile")
        self.tiles = {}
        for i, name in enumerate(ROI_NAMES):
            t = CounterTile(grid, name, ROI_HEX[name], width=198, height=124)
            t.grid(row=i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
            self.tiles[name] = t

        self.banner = PhaseBanner(live, width=410, height=70)
        self.banner.pack(fill="x", pady=(8, 0))

        # Settings tab
        det = ctk.CTkFrame(tune, corner_radius=12, fg_color=RAISED)
        det.pack(fill="x", pady=(4, 8))
        ctk.CTkLabel(det, text="Detection", text_color=INK,
                     font=ctk.CTkFont(family=FONT_UI, size=13, weight="bold")
                     ).pack(anchor="w", padx=14, pady=(12, 0))
        self.engine_lbl = ctk.CTkLabel(det, text="Engine: starting", text_color=MUTED,
                                       font=ctk.CTkFont(family=FONT_UI, size=11))
        self.engine_lbl.pack(anchor="w", padx=14, pady=(0, 6))

        slider_kw = dict(height=16, progress_color=ACCENT, button_color=INK,
                         button_hover_color="#FFFFFF", fg_color=EDGE)
        sensitivity = 70 - int(self.settings.get("threshold_value", 25))
        self.thresh_lbl = ctk.CTkLabel(
            det, text=f"Light sensitivity: {sensitivity}",
            text_color=MUTED, font=ctk.CTkFont(family=FONT_UI, size=11))
        self.thresh_lbl.pack(anchor="w", padx=14)
        self.thresh_slider = ctk.CTkSlider(det, from_=10, to=60, number_of_steps=50,
                                           command=self.on_thresh_change, **slider_kw)
        # Detection uses a foreground threshold: lower threshold means higher
        # sensitivity.  The UI is deliberately inverted so moving right means
        # "more sensitive", which matches the label the user sees.
        self.thresh_slider.set(sensitivity)
        self.thresh_slider.pack(fill="x", padx=14, pady=(2, 8))

        self.area_lbl = ctk.CTkLabel(
            det, text=f"Minimum vehicle size: {self.settings.get('min_contour_area', 400)} px",
            text_color=MUTED, font=ctk.CTkFont(family=FONT_UI, size=11))
        self.area_lbl.pack(anchor="w", padx=14)
        self.area_slider = ctk.CTkSlider(det, from_=100, to=1500, number_of_steps=28,
                                         command=self.on_area_change, **slider_kw)
        self.area_slider.set(self.settings.get("min_contour_area", 400))
        self.area_slider.pack(fill="x", padx=14, pady=(2, 14))

        demo = ctk.CTkFrame(tune, corner_radius=12, fg_color=RAISED)
        demo.pack(fill="x", pady=(0, 8))
        self.demo_var = ctk.BooleanVar(value=False)
        ctk.CTkSwitch(demo, text="Demo traffic (display only)", variable=self.demo_var,
                      progress_color=ACCENT, button_color=INK, button_hover_color="#FFFFFF",
                      fg_color=EDGE, text_color=INK,
                      font=ctk.CTkFont(family=FONT_UI, size=12, weight="bold")
                      ).pack(anchor="w", padx=14, pady=(12, 2))
        for line in ("Simulates vehicle counts and a signal cycle", "so you can show the 3D junction without a",
                     "camera or ESP32."):
            ctk.CTkLabel(demo, text=line, text_color=MUTED, anchor="w",
                         font=ctk.CTkFont(family=FONT_UI, size=11)).pack(anchor="w", padx=14)
        ctk.CTkFrame(demo, height=8, fg_color="transparent").pack()

        esp = ctk.CTkFrame(tune, corner_radius=12, fg_color=RAISED)
        esp.pack(fill="x")
        ctk.CTkLabel(esp, text="ESP32 controller", text_color=INK,
                     font=ctk.CTkFont(family=FONT_UI, size=13, weight="bold")
                     ).pack(anchor="w", padx=14, pady=(12, 6))
        row = ctk.CTkFrame(esp, fg_color="transparent")
        row.pack(fill="x", padx=14)
        ctk.CTkLabel(row, text="IP address", text_color=MUTED,
                     font=ctk.CTkFont(family=FONT_UI, size=11)).pack(side="left")
        self.ip_input = ctk.CTkEntry(row, height=30, fg_color=BG, border_color=EDGE,
                                     border_width=1, text_color=INK,
                                     placeholder_text="192.168.1.200")
        self.ip_input.insert(0, str(self.settings.get("esp32_ip", "192.168.1.200")))
        self.ip_input.pack(side="left", fill="x", expand=True, padx=(10, 0))
        self.esp_lbl = ctk.CTkLabel(esp, text="Status: Ready", text_color=MUTED,
                                    font=ctk.CTkFont(family=FONT_UI, size=11))
        self.esp_lbl.pack(anchor="w", padx=14, pady=(8, 14))

        # Manual tab: blank green time keeps the automatic timing rule.
        manual_card = ctk.CTkFrame(manual_tab, corner_radius=12, fg_color=RAISED)
        manual_card.pack(fill="x", padx=8, pady=8)
        ctk.CTkLabel(manual_card, text="Manual mode", text_color=INK,
                     font=ctk.CTkFont(family=FONT_UI, size=14, weight="bold")
                     ).pack(anchor="w", padx=14, pady=(14, 4))
        self.manual_var = ctk.BooleanVar(value=False)
        ctk.CTkSwitch(manual_card, text="Use manual lane values", variable=self.manual_var,
                      progress_color=ACCENT, button_color=INK, button_hover_color="#FFFFFF",
                      fg_color=EDGE, text_color=INK,
                      font=ctk.CTkFont(family=FONT_UI, size=12, weight="bold")
                      ).pack(anchor="w", padx=14, pady=(2, 10))
        headers = ctk.CTkFrame(manual_card, fg_color="transparent")
        headers.pack(fill="x", padx=14)
        ctk.CTkLabel(headers, text="Lane", width=70, anchor="w", text_color=MUTED).pack(side="left")
        ctk.CTkLabel(headers, text="Vehicles", width=90, text_color=MUTED).pack(side="left")
        ctk.CTkLabel(headers, text="Green seconds", width=120, text_color=MUTED).pack(side="left")
        self.manual_entries = {}
        for name in ROI_NAMES:
            row = ctk.CTkFrame(manual_card, fg_color="transparent")
            row.pack(fill="x", padx=14, pady=3)
            ctk.CTkLabel(row, text=name, width=70, anchor="w", text_color=ROI_HEX[name],
                         font=ctk.CTkFont(family=FONT_UI, size=12, weight="bold")).pack(side="left")
            count = ctk.CTkEntry(row, width=90, height=29, fg_color=BG, border_color=EDGE,
                                 text_color=INK, placeholder_text="0-30")
            count.pack(side="left")
            seconds = ctk.CTkEntry(row, width=120, height=29, fg_color=BG, border_color=EDGE,
                                   text_color=INK, placeholder_text="auto")
            seconds.pack(side="left", padx=(10, 0))
            self.manual_entries[name] = (count, seconds)
        Button3D(manual_card, "Apply manual values", width=190, height=38, color=ACCENT,
                 bg=RAISED, command=self.apply_manual).pack(anchor="w", padx=14, pady=(14, 8))
        self.manual_status = ctk.CTkLabel(manual_card, text="Manual mode is off", text_color=MUTED,
                                          font=ctk.CTkFont(family=FONT_UI, size=11))
        self.manual_status.pack(anchor="w", padx=14, pady=(0, 14))

        # Bottom bar contents
        cam = ctk.CTkFrame(bottom, fg_color="transparent")
        cam.pack(side="left", padx=18)
        ctk.CTkLabel(cam, text="Camera", text_color=MUTED,
                     font=ctk.CTkFont(family=FONT_UI, size=12, weight="bold")
                     ).pack(side="left", padx=(0, 8))
        self.cam_opt = ctk.CTkComboBox(
            cam, values=["1 (Phone / DroidCam)", "0 (Laptop Webcam)"], width=190, height=32,
            command=self.change_camera, fg_color=RAISED, border_color=EDGE,
            button_color=ACCENT, button_hover_color=ACCENT_HI, text_color=INK,
            dropdown_fg_color=SURFACE, dropdown_hover_color=RAISED)
        self.cam_opt.set("1 (Phone / DroidCam)" if str(self.settings.get("camera_source")) == "1"
                         else "0 (Laptop Webcam)")
        self.cam_opt.pack(side="left")

        self.rebuild_btn = Button3D(bottom, "Rebuild background", width=170, height=40,
                                    color="#34404D", text_color=INK, bg=SURFACE,
                                    command=self.rebuild_bg_action)
        self.rebuild_btn.pack(side="left", padx=10)
        self.emg_btn = Button3D(bottom, "Emergency", width=150, height=42, color=WARN,
                                text_color="#2A1A00", bg=SURFACE, command=self.open_emergency,
                                font=(FONT_UI, 12, "bold"))
        self.emg_btn.pack(side="left", padx=10)

        self.power_btn = Button3D(bottom, "Stop system", width=170, height=42, color=BAD,
                                  text_color="#FFFFFF", bg=SURFACE, command=self.toggle_power,
                                  font=(FONT_UI, 12, "bold"))
        self.power_btn.pack(side="right", padx=18)

    # ─── ACTIONS ──────────────────────────────────────────────────────────────
    def on_thresh_change(self, val):
        sensitivity = int(val)
        threshold = 70 - sensitivity
        self.settings["threshold_value"] = threshold
        self.engine.settings["threshold_value"] = threshold
        self.thresh_lbl.configure(text=f"Light sensitivity: {sensitivity}")

    def on_area_change(self, val):
        v = int(val)
        self.settings["min_contour_area"] = v
        self.engine.settings["min_contour_area"] = v
        self.area_lbl.configure(text=f"Minimum vehicle size: {v} px")

    def apply_manual(self):
        counts, seconds = {}, {}
        for name, (count_entry, seconds_entry) in self.manual_entries.items():
            count, count_ok = parse_manual_value(count_entry.get(), 0, 30)
            green, green_ok = parse_manual_value(seconds_entry.get(), 0, 300)
            if not (count_ok and green_ok):
                self.manual_status.configure(text=f"Invalid {name} value: vehicles 0-30, seconds 0-300",
                                             text_color=BAD)
                return
            counts[name], seconds[name] = count, green
        enabled = self.manual_var.get()
        manual.set(enabled, counts, seconds)
        with self.engine.lock:
            self.engine.manual_counts = dict(counts) if enabled else None
        self.manual_status.configure(
            text="Manual values applied" if enabled else "Manual mode is off; camera values are active",
            text_color=GOOD if enabled else MUTED)

    def _show_running(self, ok):
        if ok:
            self.status_pill.set("ok", "Running")
            self.power_btn.restyle(text="Stop system", color=BAD)
        else:
            self.status_pill.set("bad", "Camera error")
            self.power_btn.restyle(text="Start system", color=GOOD, text_color="#06210F")

    def auto_start_camera(self):
        print("[INFO] Auto-starting camera engine...")
        self._show_running(self.engine.start())

    def toggle_power(self):
        if self.engine.running:
            self.engine.stop()
            self.status_pill.set("bad", "Stopped")
            self.power_btn.restyle(text="Start system", color=GOOD, text_color="#06210F")
        else:
            self.settings["esp32_ip"] = self.ip_input.get().strip()
            self.engine.settings["esp32_ip"] = self.settings["esp32_ip"]
            self.save_settings()
            self._show_running(self.engine.start())

    def change_camera(self, choice):
        idx = "1" if "1" in choice else "0"
        self.settings["camera_source"] = idx
        self.engine.settings["camera_source"] = idx
        self.save_settings()
        if self.engine.running:
            self.engine.stop()
            self.after(500, self.engine.start)

    def set_view_mode(self, mode):
        self.view_mode = mode
        self.view_title.configure(text={"Live View": "Live camera", "Mask View": "Detection mask",
                                        "3D Junction": "3D junction"}.get(mode, "Live camera"))
        if mode == "3D Junction":
            self.canvas.configure(cursor="hand2")
            if self.scene3d is None:
                self.scene3d = Scene3D()
            self.scene3d.reset()
        else:
            self.canvas.configure(cursor="cross")

    def rebuild_bg_action(self):
        if self.engine.running:
            self.engine.trigger_rebuild_background()

    def open_emergency(self):
        if self.emergency_lane:
            self.end_emergency()
            return
        with self.engine.lock:
            frame = self.engine.current_frame.copy() if self.engine.current_frame is not None else None
        open_emergency_dialog(self, frame, dict(self.engine.rois), ROI_HEX, self.start_emergency)

    def start_emergency(self, lane):
        self.emergency_lane = lane
        self.engine.set_emergency(lane)
        self.buzzer.start()
        self.emg_btn.restyle(text="End emergency", color=BAD, text_color="#FFFFFF")

    def end_emergency(self):
        self.emergency_lane = None
        self.engine.set_emergency(None)
        self.buzzer.stop()
        self.emg_btn.restyle(text="Emergency", color=WARN, text_color="#2A1A00")

    def _emergency_heartbeat(self):
        if self.emergency_lane:
            self.engine.set_emergency(self.emergency_lane)
        self.after(1000, self._emergency_heartbeat)

    def start_drawing_lane(self, name):
        if self.view_mode == "3D Junction":      # lanes are drawn on the camera picture
            self.mode_btn.set("Live View")
            self.set_view_mode("Live View")
        self.is_drawing_roi = True
        self.active_drawing_lane = name
        for lane_name, btn in self.lane_btns.items():
            btn.restyle(text="Drawing…" if lane_name == name else lane_name)

    def _scene_ready(self):
        return self.view_mode == "3D Junction" and self.scene3d is not None and self.scene3d.ok

    def on_press(self, event):
        if self.view_mode == "3D Junction":
            if self._scene_ready():
                act = self.scene3d.hit(event.x, event.y)
                if act:
                    self.scene3d.act(act)
                    self._p3 = None
                else:
                    self._p3 = (event.x, event.y)
                    self.canvas.configure(cursor="fleur")
            return
        if self.is_drawing_roi:
            self.drag_start = (event.x, event.y)
            self.drag_current = (event.x, event.y)

    def on_drag(self, event):
        if self.view_mode == "3D Junction":
            if self._p3 and self._scene_ready():
                self.scene3d.pan_by(event.x - self._p3[0], event.y - self._p3[1])
                self._p3 = (event.x, event.y)
            return
        if self.is_drawing_roi and self.drag_start:
            self.drag_current = (event.x, event.y)

    def on_press_r(self, event):
        self._rot_acc = 0
        self._p3r = event.x

    def on_drag_r(self, event):
        if not self._scene_ready():
            return
        self._rot_acc += event.x - getattr(self, "_p3r", event.x)
        self._p3r = event.x
        if abs(self._rot_acc) > 90:
            self.scene3d.rotate(-1 if self._rot_acc > 0 else 1)
            self._rot_acc = 0

    def on_wheel(self, event, delta=None):
        if self._scene_ready():
            d = delta if delta is not None else event.delta
            self.scene3d.zoom_by(1.18 if d > 0 else 1 / 1.18, event.x, event.y)

    def on_double(self, event):
        if self._scene_ready() and self.scene3d.hit(event.x, event.y) is None:
            self.scene3d.reset_view()

    def on_release(self, event):
        if self.view_mode == "3D Junction":
            self._p3 = None
            self.canvas.configure(cursor="hand2")
            return
        if self.is_drawing_roi and self.drag_start and self.active_drawing_lane:
            x1, y1 = self.drag_start
            x2, y2 = event.x, event.y
            rx, ry = min(x1, x2), min(y1, y2)
            rw, rh = abs(x2 - x1), abs(y2 - y1)

            with self.engine.lock:
                frame = self.engine.current_frame

            if frame is not None:
                fh, fw = frame.shape[:2]
                cw = max(1, self.canvas.winfo_width())
                ch = max(1, self.canvas.winfo_height())
                sx, sy = fw / cw, fh / ch
                self.engine.rois[self.active_drawing_lane] = (
                    int(rx * sx), int(ry * sy), int(rw * sx), int(rh * sy))

            self.lane_btns[self.active_drawing_lane].restyle(text=self.active_drawing_lane)
            self.is_drawing_roi = False
            self.active_drawing_lane = None
            self.drag_start = None
            self.drag_current = None

    def save_lanes_action(self):
        if self.engine.save_rois():
            self.status_pill.set("ok", "Lanes saved")
            self.after(1500, lambda: self.status_pill.set(
                "ok" if self.engine.running else "bad",
                "Running" if self.engine.running else "Stopped"))

    # ─── VIDEO RENDERING ──────────────────────────────────────────────────────
    def render_overlay(self, frame, counts, contours, cw, timers=None):
        """Tinted lane areas, label chips and vehicle boxes drawn on the frame."""
        fh, fw = frame.shape[:2]
        k = max(1.0, fw / float(max(cw, 1)))
        thick = max(2, int(round(2 * k)))
        fscale = 0.55 * k

        tint = frame.copy()
        for name, (x, y, w, h) in self.engine.rois.items():
            cv2.rectangle(tint, (x, y), (x + w, y + h), ROI_COLORS.get(name, (0, 255, 0)), -1)
        cv2.addWeighted(tint, 0.16, frame, 0.84, 0, frame)

        for name, (x, y, w, h) in self.engine.rois.items():
            color = ROI_COLORS.get(name, (0, 255, 0))
            cv2.rectangle(frame, (x, y), (x + w, y + h), color, thick)
            label = f"{name}  {counts.get(name, 0)}"
            (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fscale, 1)
            pad = int(6 * k)
            cv2.rectangle(frame, (x, y), (x + tw + pad * 2, y + th + pad * 2), color, -1)
            cv2.putText(frame, label, (x + pad, y + th + pad - 1),
                        cv2.FONT_HERSHEY_SIMPLEX, fscale, (15, 11, 8), 1, cv2.LINE_AA)
            if timers and name in timers:
                draw_cv_timer(frame, x, y + th + pad * 2 + int(4 * k), timers[name], k)
            for bx, by, bw, bh in contours.get(name, []):
                cv2.rectangle(frame, (x + bx, y + by), (x + bx + bw, y + by + bh),
                              (255, 255, 255), thick)

    def draw_hud(self, cw, ch, live, label=None, dot=None):
        c = self.canvas
        label = label or ("Live" if live else "Idle")
        wchip = 34 + 7 * len(label)
        c.create_rectangle(14, 14, 14 + wchip, 38, fill="#0B0F14", outline="")
        c.create_oval(24, 22, 32, 30, fill=dot or (BAD if live else FAINT), outline="")
        c.create_text(40, 26, anchor="w", text=label, fill=INK, font=(FONT_UI, 10, "bold"))
        n = 22
        for (x, y, dx, dy) in ((6, 6, 1, 1), (cw - 6, 6, -1, 1),
                               (6, ch - 6, 1, -1), (cw - 6, ch - 6, -1, -1)):
            c.create_line(x, y + dy * n, x, y, x + dx * n, y, fill=ACCENT, width=3)
        if self.is_drawing_roi and self.active_drawing_lane:
            msg = f"Drag on the video to mark the {self.active_drawing_lane} lane"
            c.create_rectangle(cw / 2 - 190, ch - 46, cw / 2 + 190, ch - 18,
                               fill="#0B0F14", outline="")
            c.create_text(cw / 2, ch - 32, text=msg, fill=ROI_HEX[self.active_drawing_lane],
                          font=(FONT_UI, 11, "bold"))

    def demo_traffic(self, now):
        """Display-only simulation: drifting counts and timed signal phases."""
        d = self._demo
        if now >= d["next"]:
            d["next"] = now + 2.2
            for n in ROI_NAMES:
                d["counts"][n] = max(0, min(10, d["counts"][n] + random.choice((-1, 0, 0, 1, 1))))
        return dict(d["counts"]), self.demo_cycle.step(d["counts"], now)

    def draw_3d(self, cw, ch, counts, states, dt, timers=None, sim_states=None):
        if self.scene3d is None:
            self.scene3d = Scene3D()
            self.scene3d.reset()
        if not self.scene3d.ok:
            self.canvas.create_text(
                cw // 2, ch // 2, fill=MUTED, justify="center", font=(FONT_UI, 12),
                text="3D assets not found.\nKeep the 'scene3d' folder next to app.py\n"
                     f"(or run bake_3d.py to create it).\n\n{self.scene3d.error}")
            self.draw_hud(cw, ch, False, "3D junction")
            return
        try:
            img = self.scene3d.render(cw, ch, counts, states, dt, timers=timers, sim_states=sim_states)
            self._fail3d = 0
        except Exception as e:                      # never let a 3D problem stop the dashboard
            self._fail3d = getattr(self, "_fail3d", 0) + 1
            self.scene3d.reset_view()               # recover from a bad zoom/pan and try again
            self.scene3d.trans = None
            if self._fail3d > 5:                    # still failing: show the reason
                self.scene3d.ok, self.scene3d.error = False, f"Render error: {e}"
            return
        self.tk_image_ref = ImageTk.PhotoImage(img)
        self.canvas.create_image(0, 0, anchor="nw", image=self.tk_image_ref)
        self.draw_hud(cw, ch, True, "3D junction", dot=ACCENT)

    # ─── REAL-TIME GUI REFRESH ────────────────────────────────────────────────
    def gui_refresh_loop(self):
        with self.engine.lock:
            frame = self.engine.current_frame.copy() if self.engine.current_frame is not None else None
            fg = self.engine.fg_mask.copy() if self.engine.fg_mask is not None else None
            counts = self.engine.counts.copy()
            contours = self.engine.contours_by_roi.copy()
            controller_state = self.engine.controller_state
            recommended_phase = self.engine.recommended_phase
            esp_status = self.engine.esp32_status
            esp_ok = self.engine.esp32_ok
            fps = self.engine.fps
            is_building_bg = self.engine.is_building_bg
            bg_progress = self.engine.bg_progress

        now = time.perf_counter()
        dt = now - self._last_t
        self._last_t = now
        if manual.enabled:
            counts = dict(manual.counts)
            if self.demo_var.get() or not esp_ok or controller_state is None:
                controller_state = self.demo_cycle.step(counts, now)
        elif self.demo_var.get():
            counts, controller_state = self.demo_traffic(now)
        elif not esp_ok or controller_state is None:
            # Keep the visual signal cycle running while the controller is
            # offline. The ESP32 immediately becomes authoritative on return.
            controller_state = self.demo_cycle.step(counts, now)

        self.phase_timer.update(controller_state, counts)
        timers = self.phase_timer.lane_info(counts)
        states = sim_states = lane_states(controller_state)
        emg = self.emergency_lane
        if emg:
            states = emergency_states(emg)
            sim_states = emergency_states(emg, steady=True)
            timers = emergency_info(emg)

        cw = self.canvas.winfo_width()
        ch = self.canvas.winfo_height()
        if cw < 200:
            cw = self.canvas_w
        if ch < 200:
            ch = self.canvas_h

        self.canvas.delete("all")
        if self.view_mode == "3D Junction":
            self.draw_3d(cw, ch, counts, states, dt, timers, sim_states)
        elif frame is not None:
            if self.view_mode == "Mask View" and fg is not None:
                render_frame = cv2.cvtColor(fg, cv2.COLOR_GRAY2BGR)
            else:
                render_frame = frame.copy()
            self.render_overlay(render_frame, counts, contours, cw, timers)

            resized = cv2.resize(render_frame, (cw, ch))
            rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
            self.tk_image_ref = ImageTk.PhotoImage(image=Image.fromarray(rgb))
            self.canvas.create_image(0, 0, anchor="nw", image=self.tk_image_ref)

            if self.is_drawing_roi and self.drag_start and self.drag_current:
                x1, y1 = self.drag_start
                x2, y2 = self.drag_current
                self.canvas.create_rectangle(
                    x1, y1, x2, y2, outline=ROI_HEX.get(self.active_drawing_lane, "#FFFFFF"),
                    width=2, dash=(5, 4))

            if is_building_bg:
                self.canvas.create_rectangle(cw / 2 - 170, ch / 2 - 40, cw / 2 + 170, ch / 2 + 40,
                                             fill="#0B0F14", outline="")
                self.canvas.create_text(
                    cw // 2, ch // 2, fill=WARN, justify="center", font=(FONT_UI, 13, "bold"),
                    text=f"Learning the empty road… {bg_progress}%\nKeep vehicles out of view")
            self.draw_hud(cw, ch, True)
        else:
            self.canvas.create_text(
                cw // 2, ch // 2, fill=MUTED, justify="center", font=(FONT_UI, 13),
                text="Connecting to the camera…\nCheck that DroidCam is connected and running.")
            self.draw_hud(cw, ch, False)

        if emg:
            draw_emergency_overlay(self.canvas, cw, ch, emg, blink_on())

        # Signals, counters, junction, banner
        for name in ROI_NAMES:
            self.tiles[name].update_tile(int(counts.get(name, 0)), states[name], timers[name])
        self._tick += 1
        if self._tick % 2 == 0:
            self.junction.update_view(counts, states, timers, sim_states)

        phase_text = {
            "PHASE_A_GREEN":  ("North + South", "Green light", "green"),
            "PHASE_A_YELLOW": ("North + South", "Yellow, clearing the junction", "yellow"),
            "PHASE_B_GREEN":  ("East + West", "Green light", "green"),
            "PHASE_B_YELLOW": ("East + West", "Yellow, clearing the junction", "yellow"),
            "ALL_RED": ("All lanes red", "No vehicle detected", "red"),
        }
        if emg:
            self.banner.update_banner("EMERGENCY", f"{emg} lane open  -  all other lanes stopped",
                                      "red" if blink_on() else "off")
        elif controller_state in phase_text:
            title, sub, lamp = phase_text[controller_state]
            left = self.phase_timer.remaining_text()
            if left != "--":
                sub = f"{sub}  -  {left} left"
            self.banner.update_banner(title, sub, lamp)
        else:
            self.banner.update_banner("Waiting for the ESP32",
                                      f"Priority will go to {recommended_phase}", "off")

        self.engine_lbl.configure(text="Engine: OpenCV foreground detection")
        soft = (not esp_ok) or self.demo_var.get()
        self.esp_lbl.configure(
            text=f"Status: {esp_status}" + ("  |  software signals" if soft else ""),
            text_color=GOOD if esp_ok else BAD)
        self.fps_lbl.configure(text=f"{fps} fps")

        self.after(33, self.gui_refresh_loop)

    def on_closing(self):
        self.buzzer.stop()
        if self.emergency_lane:
            self.engine.set_emergency(None, wait=True)
        self.engine.stop()
        self.destroy()


# ─── ENTRY POINT ──────────────────────────────────────────────────────────────
if __name__ == "__main__":
    import socket
    try:
        _lock_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        _lock_socket.bind(("127.0.0.1", 49199))
    except Exception:
        print("[WARN] TrafficAI is already open! Please close the existing window.")
        sys.exit(0)

    app = TrafficApp()
    app.protocol("WM_DELETE_WINDOW", app.on_closing)
    app.mainloop()
