"""
signal_timers.py - green-time rules, countdown timers and timer drawing for TrafficAI.

Keep this file in the same folder as app.py.

Timing rule (edit the constants below to change it):
    6 or more vehicles in a lane ........ 25 s green
    3 to 5 vehicles ..................... 15 s green
    1 or 2 vehicles ..................... 10 s green
    no vehicle .......................... red + "No vehicle" warning

North and South share one signal phase (A), East and West share the other (B),
so a phase gets the longer time of its two lanes. A phase whose lanes are both
empty is skipped.

Manual mode: `manual` holds typed-in vehicle counts and per-lane green seconds that
replace the camera count and the fixed rule (blank seconds = automatic rule).

Emergency mode: every signal blinks red, the chosen lane blinks green, and a
buzzer sounds. See emergency_states(), EmergencyBuzzer and open_emergency_dialog().
"""

import math
import threading
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROI_NAMES = ["North", "East", "South", "West"]
PAIR_LANES = {"A": ("North", "South"), "B": ("East", "West")}
LANE_PAIR = {"North": "A", "South": "A", "East": "B", "West": "B"}

# ─── TIMING RULES ─────────────────────────────────────────────────────────────
HIGH_FROM, MID_FROM = 6, 3                       # vehicle count thresholds
HIGH_SECONDS, MID_SECONDS, LOW_SECONDS = 25, 15, 10
YELLOW_SECONDS = 3                               # must match the ESP32 yellow time
WARNING_TEXT = "No vehicle"

# controller state -> (phase pair, lamp)
PHASES = {
    "PHASE_A_GREEN":  ("A", "green"),
    "PHASE_A_YELLOW": ("A", "yellow"),
    "PHASE_B_GREEN":  ("B", "green"),
    "PHASE_B_YELLOW": ("B", "yellow"),
}

COL = {"red": "#FF4D5E", "yellow": "#FFB52E", "green": "#2FD07A", "off": "#8D9AAB"}
WARN = "#FFB52E"
INK, MUTED, BG, CHIP_FACE = "#EAEFF5", "#8D9AAB", "#0E1217", "#222C37"
FONT_UI, FONT_NUM = "Segoe UI", "Bahnschrift"


class ManualControl:
    """Typed-in vehicle counts and green seconds that replace the camera count and
    the fixed rule. A seconds value of 0 means: use the automatic rule for that lane."""

    def __init__(self):
        self.enabled = False
        self.counts = {n: 0 for n in ROI_NAMES}
        self.seconds = {n: 0 for n in ROI_NAMES}

    def set(self, enabled, counts, seconds):
        self.enabled = bool(enabled)
        self.counts = {n: int(counts.get(n, 0)) for n in ROI_NAMES}
        self.seconds = {n: int(seconds.get(n, 0)) for n in ROI_NAMES}


manual = ManualControl()          # shared by the dashboard, the timers and the ESP32 sender


def parse_manual_value(text, lo, hi):
    """Whole number from an entry box. Blank means 0. Returns (value, ok)."""
    text = str(text).strip()
    if text == "":
        return 0, True
    if not text.isdigit():
        return 0, False
    v = int(text)
    return (v, True) if lo <= v <= hi else (0, False)


def green_time(count, lane=None):
    """Green seconds a lane asks for. 0 vehicles = 0 (red, no vehicle warning).
    In manual mode a typed seconds value for the lane wins over the rule."""
    count = int(count)
    if count <= 0:
        return 0
    if manual.enabled and lane and manual.seconds.get(lane, 0) > 0:
        return int(manual.seconds[lane])
    if count >= HIGH_FROM:
        return HIGH_SECONDS
    if count >= MID_FROM:
        return MID_SECONDS
    return LOW_SECONDS


def pair_green_time(counts, pair):
    a, b = PAIR_LANES[pair]
    return max(green_time(counts.get(a, 0), a), green_time(counts.get(b, 0), b))


def phase_green_times(counts):
    """(North+South seconds, East+West seconds). 0 means: skip that phase."""
    return pair_green_time(counts, "A"), pair_green_time(counts, "B")


# ─── COUNTDOWN TRACKING ───────────────────────────────────────────────────────
class PhaseTimer:
    """Follows the controller's reported phase and counts down each lane's timer.

    The green length is fixed when a green phase starts, from the counts at that
    moment. A red lane shows how long until its own green (rest of the current
    green plus the yellow).
    """

    def __init__(self):
        self.state = None
        self.start = 0.0
        self.total = 0.0

    def _planned(self, state, counts):
        info = PHASES.get(state)
        if info is None:
            return 0.0
        pair, lamp = info
        return float(YELLOW_SECONDS if lamp == "yellow" else pair_green_time(counts, pair))

    def update(self, controller_state, counts, now=None):
        now = time.monotonic() if now is None else now
        if controller_state != self.state:
            self.state = controller_state
            self.start = now
            self.total = self._planned(controller_state, counts)
            return
        info = PHASES.get(self.state)
        # still green after the time ran out (controller kept the same green): start a new period
        if info and info[1] == "green" and now - self.start >= self.total + 0.5:
            self.start = now
            self.total = self._planned(self.state, counts)

    def remaining(self, now=None):
        if self.state not in PHASES:
            return None
        now = time.monotonic() if now is None else now
        return max(0.0, self.total - (now - self.start))

    def remaining_text(self, now=None):
        rem = self.remaining(now)
        return "--" if rem is None else f"{math.ceil(rem)}s"

    def lane_info(self, counts, now=None):
        """Per-lane dict: state, label, secs, secs_text, warn, plan, frac, count."""
        now = time.monotonic() if now is None else now
        cur = PHASES.get(self.state)
        rem = self.remaining(now)
        out = {}
        for name in ROI_NAMES:
            count = int(counts.get(name, 0))
            lamp, secs, frac = "off", None, 0.0
            if cur is None:
                if self.state == "ALL_RED":
                    lamp = "red"
            else:
                pair, phase = cur
                if LANE_PAIR[name] == pair:
                    lamp, secs = phase, rem
                    frac = (rem / self.total) if self.total else 0.0
                else:
                    lamp = "red"
                    secs = rem + (YELLOW_SECONDS if phase == "green" else 0)
            out[name] = {
                "state": lamp,
                "label": lamp.upper() if lamp != "off" else "--",
                "secs": secs,
                "secs_text": "--" if secs is None else f"{math.ceil(secs)}s",
                "warn": count <= 0,
                "plan": green_time(count, name),
                "frac": max(0.0, min(1.0, frac)),
                "count": count,
            }
        return out


class DemoCycle:
    """Demo-mode controller that follows the same timing rules as the real one."""

    def __init__(self):
        self.state, self.t0, self.dur = None, 0.0, 0.0

    def _enter(self, state, counts, now):
        pair, lamp = PHASES[state]
        self.state, self.t0 = state, now
        self.dur = YELLOW_SECONDS if lamp == "yellow" else pair_green_time(counts, pair)

    def step(self, counts, now):
        a, b = phase_green_times(counts)
        if a == 0 and b == 0:                      # nobody anywhere: everything red
            if self.state != "ALL_RED":
                self.state, self.t0, self.dur = "ALL_RED", now, 0.0
            return self.state
        if self.state in (None, "ALL_RED"):
            self._enter("PHASE_A_GREEN" if a else "PHASE_B_GREEN", counts, now)
        if now - self.t0 < self.dur:
            return self.state
        pair, lamp = PHASES[self.state]
        other = "B" if pair == "A" else "A"
        waiting = pair_green_time(counts, other) > 0
        if lamp == "green":
            self._enter(f"PHASE_{pair}_YELLOW" if waiting else self.state, counts, now)
        else:
            self._enter(f"PHASE_{other if waiting else pair}_GREEN", counts, now)
        return self.state


# ─── DRAWING: OPENCV (live video) ─────────────────────────────────────────────
def _rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def _bgr(h):
    r, g, b = _rgb(h)
    return (b, g, r)


def draw_cv_timer(frame, x, y, info, k=1.0):
    """Timer chip (lamp dot, state, seconds, progress bar) plus a warning chip.

    (x, y) is the top-left corner; call it just below the lane's label chip.
    """
    font = cv2.FONT_HERSHEY_SIMPLEX
    pad, fs = int(6 * k), 0.62 * k
    col = _bgr(COL.get(info["state"], COL["off"]))
    text = "--" if info["label"] == "--" else f"{info['label']}  {info['secs_text']}"
    (tw, th), _ = cv2.getTextSize(text, font, fs, 2)
    r = max(3, int(5 * k))
    w, h = pad * 3 + r * 2 + tw, th + pad * 2
    cv2.rectangle(frame, (x, y), (x + w, y + h), (20, 15, 11), -1)
    cv2.circle(frame, (x + pad + r, y + h // 2), r, col, -1, cv2.LINE_AA)
    cv2.putText(frame, text, (x + pad * 2 + r * 2, y + h // 2 + th // 2),
                font, fs, col, 2, cv2.LINE_AA)
    bar_h = max(2, int(3 * k))
    if info["frac"] > 0:
        cv2.rectangle(frame, (x, y + h), (x + int(w * info["frac"]), y + h + bar_h), col, -1)
    if info["warn"]:
        text2 = WARNING_TEXT.upper()
        (tw2, th2), _ = cv2.getTextSize(text2, font, fs * 0.9, 2)
        y2 = y + h + bar_h + int(4 * k)
        w2, h2 = pad * 3 + int(14 * k) + tw2, th2 + pad * 2
        wc = _bgr(WARN)
        cv2.rectangle(frame, (x, y2), (x + w2, y2 + h2), wc, -1)
        tri = int(7 * k)
        cx, cy = x + pad + tri, y2 + h2 // 2
        cv2.fillPoly(frame, [np.array(
            [[cx, cy - tri], [cx + tri, cy + tri - 1], [cx - tri, cy + tri - 1]], "int32")], (20, 15, 11))
        cv2.putText(frame, "!", (cx - int(3 * k), cy + tri - int(3 * k)), font, 0.4 * k,
                    wc, 1, cv2.LINE_AA)
        cv2.putText(frame, text2, (x + pad * 2 + int(14 * k), y2 + h2 // 2 + th2 // 2),
                    font, fs * 0.9, (20, 15, 11), 2, cv2.LINE_AA)


# ─── DRAWING: TKINTER (side panel) ────────────────────────────────────────────
def draw_tile_timer(c, x, y, info):
    """Timer readout centred on (x, y): state caption above, seconds below."""
    col = COL.get(info["state"], COL["off"])
    c.create_text(x, y - 22, text=info["label"], fill=MUTED, font=(FONT_UI, 8, "bold"))
    c.create_text(x, y, text=info["secs_text"], fill=col, font=(FONT_NUM, 20, "bold"))


def draw_tile_warning(c, x, y):
    """Amber warning triangle and 'No vehicle' text, left edge at x."""
    c.create_polygon(x + 8, y - 7, x + 16, y + 6, x, y + 6, fill=WARN, outline="")
    c.create_text(x + 8, y + 1, text="!", fill="#0B0F14", font=(FONT_UI, 7, "bold"))
    c.create_text(x + 24, y, anchor="w", text=WARNING_TEXT, fill=WARN,
                  font=(FONT_UI, 10, "bold"))


def draw_pole_timer(c, x, y, info):
    """Small seconds label under a signal head in the isometric side view."""
    col = COL.get(info["state"], COL["off"])
    c.create_rectangle(x - 15, y - 8, x + 15, y + 8, fill="#0B0F14", outline="")
    c.create_text(x, y, text=info["secs_text"], fill=col, font=(FONT_NUM, 9, "bold"))
    if info["warn"]:
        c.create_text(x, y + 14, text="!", fill=WARN, font=(FONT_UI, 9, "bold"))


# ─── DRAWING: PIL (labels in the 3D junction) ─────────────────────────────────
_FONTS = {}
_UI_FONTS = ("segoeuib.ttf", "SegoeUI-Bold.ttf", "DejaVuSans-Bold.ttf", "Arial Bold.ttf", "arialbd.ttf")
_NUM_FONTS = ("bahnschrift.ttf", "segoeuib.ttf", "DejaVuSans-Bold.ttf", "arialbd.ttf")


def _font(names, size):
    key = (names, size)
    f = _FONTS.get(key)
    if f is None:
        for n in names:
            try:
                f = ImageFont.truetype(n, size)
                break
            except Exception:
                continue
        if f is None:
            f = ImageFont.load_default()
        _FONTS[key] = f
    return f


def make_lane_chip(lane, accent, count, shown, state, info, ow):
    """Label for the 3D view: lane name, vehicle count, big timer, signal lamp,
    and a 'No vehicle' strip underneath when the lane is empty. Returns RGBA."""
    S = 3
    k = max(0.8, min(1.25, ow / 900.0))
    f_lane = _font(_UI_FONTS, int(12 * k * S))
    f_cnt = _font(_NUM_FONTS, int(18 * k * S))
    f_tim = _font(_NUM_FONTS, int(22 * k * S))
    f_small = _font(_UI_FONTS, int(11 * k * S))
    meas = ImageDraw.Draw(Image.new("RGBA", (4, 4)))

    def tw(t, f):
        return meas.textlength(t, font=f)

    secs = info["secs_text"] if info else "--"
    lamp = COL.get(state, COL["off"])
    extra = f"+{count - shown}" if count > shown else ""
    bar, pad, gap = 7 * k * S, 14 * k * S, 12 * k * S
    lamp_r = 6.5 * k * S
    W = (bar + pad + tw(lane, f_lane) + gap + tw(str(count), f_cnt)
         + ((gap * 0.5 + tw(extra, f_lane)) if extra else 0)
         + gap + tw(secs, f_tim) + gap + lamp_r * 2 + pad * 0.8)
    H1 = 38 * k * S
    warn = bool(info and info["warn"])
    H = H1 + (24 * k * S if warn else 0)
    r = 11 * k * S
    x0 = y0 = 3 * S
    tile = Image.new("RGBA", (int(W + 6 * S), int(H + 9 * S)), (0, 0, 0, 0))
    d = ImageDraw.Draw(tile)
    d.rounded_rectangle((x0, y0 + 3 * S, x0 + W, y0 + 3 * S + H), radius=r, fill=_rgb(BG) + (255,))
    d.rounded_rectangle((x0, y0, x0 + W, y0 + H), radius=r, fill=_rgb(CHIP_FACE) + (255,))
    d.rounded_rectangle((x0, y0, x0 + bar, y0 + H1), radius=4 * k * S, fill=_rgb(accent) + (255,))
    cy = y0 + H1 / 2 + 1 * S
    x = x0 + bar + pad
    d.text((x, cy), lane, font=f_lane, fill=_rgb(INK) + (255,), anchor="lm")
    x += tw(lane, f_lane) + gap
    d.text((x, cy), str(count), font=f_cnt, fill=_rgb(INK) + (255,), anchor="lm")
    x += tw(str(count), f_cnt)
    if extra:
        x += gap * 0.5
        d.text((x, cy + 1 * S), extra, font=f_lane, fill=_rgb(WARN) + (255,), anchor="lm")
        x += tw(extra, f_lane)
    x += gap
    d.text((x, cy), secs, font=f_tim, fill=_rgb(lamp) + (255,), anchor="lm")
    x += tw(secs, f_tim) + gap
    lx = x + lamp_r
    d.ellipse((lx - lamp_r - 2 * S, cy - lamp_r - 2 * S, lx + lamp_r + 2 * S, cy + lamp_r + 2 * S),
              fill=_rgb(BG) + (255,))
    d.ellipse((lx - lamp_r, cy - lamp_r, lx + lamp_r, cy + lamp_r),
              fill=_rgb(lamp if state in PHASES_LAMPS else "#3A4450") + (255,))
    if warn:
        sy0 = y0 + H1
        try:
            d.rounded_rectangle((x0, sy0 - r, x0 + W, y0 + H), radius=r, fill=_rgb(WARN) + (255,),
                                corners=(False, False, True, True))
            d.rectangle((x0, sy0 - r, x0 + W, sy0), fill=_rgb(CHIP_FACE) + (255,))
        except TypeError:
            d.rectangle((x0, sy0, x0 + W, y0 + H), fill=_rgb(WARN) + (255,))
        wy = sy0 + (H - H1) / 2
        t = 8 * k * S
        tx = x0 + pad + t
        d.polygon([(tx, wy - t), (tx + t, wy + t), (tx - t, wy + t)], fill=_rgb(BG) + (255,))
        d.text((tx, wy + t * 0.35), "!", font=_font(_UI_FONTS, int(9 * k * S)),
               fill=_rgb(WARN) + (255,), anchor="mm")
        d.text((tx + t * 2, wy), WARNING_TEXT, font=f_small, fill=_rgb(BG) + (255,), anchor="lm")
    return tile.resize((tile.width // S, tile.height // S), Image.LANCZOS)


PHASES_LAMPS = ("red", "yellow", "green")


# ─── EMERGENCY MODE ───────────────────────────────────────────────────────────
BLINK_PERIOD = 1.0            # seconds per blink: half on, half off
PC_BUZZER = True              # beep on this computer too (Windows); set False to mute


def blink_on(now=None):
    """True during the lit half of the blink cycle (wall clock, so the buzzer matches)."""
    now = time.time() if now is None else now
    return (now % BLINK_PERIOD) < BLINK_PERIOD / 2


def emergency_states(lane, now=None, steady=False):
    """Lamp per lane in emergency: all red blinking, the chosen lane green blinking.

    steady=True returns the same colours without blinking; use it to move the
    simulated cars so they do not stutter with the blink.
    """
    on = True if steady else blink_on(now)
    return {n: (("green" if n == lane else "red") if on else "off") for n in ROI_NAMES}


def emergency_info(lane):
    """lane_info()-style dict for every lane while the emergency is on."""
    return {n: {"state": "green" if n == lane else "red", "label": "EMERGENCY",
                "secs": None, "secs_text": "GO" if n == lane else "STOP",
                "warn": False, "plan": 0, "frac": 0.0, "count": 0}
            for n in ROI_NAMES}


class EmergencyBuzzer:
    """Beeps on this computer in step with the blink. Uses winsound (Windows);
    on other systems it stays silent. The ESP32's own buzzer is driven by firmware."""

    def __init__(self, enabled=PC_BUZZER):
        self.enabled = enabled
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        if not self.enabled or (self._thread and self._thread.is_alive()):
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        try:
            import winsound
            beep = winsound.Beep
        except ImportError:
            print("[INFO] PC buzzer needs Windows (winsound); staying silent.")
            return
        half = BLINK_PERIOD / 2
        while not self._stop.is_set():
            phase = time.time() % BLINK_PERIOD
            if phase < half:
                ms = int((half - phase) * 1000)
                if ms >= 40:
                    try:
                        beep(1400, ms)
                    except Exception:
                        self._stop.wait(half)
                else:
                    self._stop.wait(0.05)
            else:
                self._stop.wait(BLINK_PERIOD - phase)


def lane_thumbnail(frame, roi, size=(260, 170), bg="#080B0F"):
    """RGB picture of one lane, cut out of the camera frame. Returns (image, has_picture)."""
    w, h = size
    canvas = Image.new("RGB", size, _rgb(bg))
    if frame is None or roi is None:
        return canvas, False
    fh, fw = frame.shape[:2]
    x, y, rw, rh = roi
    x1, y1, x2, y2 = max(0, x), max(0, y), min(fw, x + rw), min(fh, y + rh)
    if x2 - x1 < 4 or y2 - y1 < 4:
        return canvas, False
    crop = Image.fromarray(cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2RGB))
    crop.thumbnail(size, Image.LANCZOS)
    canvas.paste(crop, ((w - crop.width) // 2, (h - crop.height) // 2))
    return canvas, True


def open_emergency_dialog(master, frame, rois, lane_colors, on_select):
    """Pop-up with a picture of each lane. Clicking one calls on_select(lane_name)."""
    import tkinter as tk
    from PIL import ImageTk

    PANEL, EDGE, HOVER = "#171D24", "#2B3541", "#FF4D5E"
    top = tk.Toplevel(master)
    top.title("Emergency")
    top.configure(bg=PANEL)
    top.resizable(False, False)
    top.transient(master)
    refs = []                                    # keep PhotoImages alive

    tk.Label(top, text="Emergency: choose the lane to open", bg=PANEL, fg=INK,
             font=(FONT_UI, 14, "bold")).pack(padx=22, pady=(18, 2))
    tk.Label(top, text="All signals will blink red and the buzzer will sound. "
                       "The lane you pick will blink green.",
             bg=PANEL, fg=MUTED, font=(FONT_UI, 10)).pack(padx=22)

    grid = tk.Frame(top, bg=PANEL)
    grid.pack(padx=18, pady=12)
    tw, th = 260, 170

    def pick(name):
        top.destroy()
        on_select(name)

    for i, name in enumerate(ROI_NAMES):
        img, has_pic = lane_thumbnail(frame, rois.get(name), (tw, th))
        photo = ImageTk.PhotoImage(img)
        refs.append(photo)
        cv = tk.Canvas(grid, width=tw, height=th + 34, bg=BG, bd=0, cursor="hand2",
                       highlightthickness=3, highlightbackground=EDGE)
        cv.grid(row=i // 2, column=i % 2, padx=8, pady=8)
        cv.create_image(0, 0, anchor="nw", image=photo)
        if not has_pic:
            cv.create_text(tw / 2, th / 2, text="No camera picture", fill=MUTED,
                           font=(FONT_UI, 11))
        cv.create_rectangle(0, th, tw, th + 34, fill=CHIP_FACE, outline="")
        cv.create_rectangle(0, th, 7, th + 34, fill=lane_colors.get(name, "#FFFFFF"), outline="")
        cv.create_text(20, th + 17, anchor="w", text=f"{name} road", fill=INK,
                       font=(FONT_UI, 12, "bold"))
        cv.bind("<Enter>", lambda e, c=cv: c.configure(highlightbackground=HOVER))
        cv.bind("<Leave>", lambda e, c=cv: c.configure(highlightbackground=EDGE))
        cv.bind("<Button-1>", lambda e, n=name: pick(n))

    tk.Button(top, text="Cancel", command=top.destroy, bg="#26303B", fg=INK,
              activebackground="#2B3541", activeforeground=INK, bd=0, padx=22, pady=6,
              font=(FONT_UI, 11, "bold"), cursor="hand2").pack(pady=(0, 18))
    top.bind("<Escape>", lambda e: top.destroy())
    top.update_idletasks()
    try:                                         # centre over the main window
        x = master.winfo_rootx() + (master.winfo_width() - top.winfo_width()) // 2
        y = master.winfo_rooty() + (master.winfo_height() - top.winfo_height()) // 2
        top.geometry(f"+{max(0, x)}+{max(0, y)}")
    except Exception:
        pass
    top.after(60, lambda: _safe_grab(top))
    return top


def _safe_grab(win):
    try:
        win.grab_set()
        win.focus_set()
    except Exception:
        pass


def draw_emergency_overlay(c, cw, ch, lane, on):
    """Blinking red frame and a title chip over whichever view is showing."""
    if on:
        c.create_rectangle(3, 3, cw - 3, ch - 3, outline=COL["red"], width=6)
    text = f"EMERGENCY  -  {lane.upper()} LANE OPEN"
    w = 30 + 9 * len(text)
    c.create_rectangle(cw / 2 - w / 2, 14, cw / 2 + w / 2, 44,
                       fill=COL["red"] if on else "#5A1D25", outline="")
    c.create_text(cw / 2, 29, text=text, fill="#FFFFFF", font=(FONT_UI, 11, "bold"))
