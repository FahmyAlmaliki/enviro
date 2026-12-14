#!/usr/bin/env python3
"""HMI Enviro Monitor (pygame) untuk touchscreen 7" 800x480.

Program ini TIDAK membaca sensor. Ia "menyadap" output program enviro_node.py
lewat journal systemd:

    journalctl -u enviro-monitor.service -f -o cat

lalu menampilkan nilai terbaru, warna status, grafik tren, status servis,
status upload API, status kipas PWM, dan log peringatan/error.

Kontrol:
    - Ketuk kartu sensor  -> grafik detail
    - Ketuk di layar detail -> kembali
    - Tahan judul "ENVIRO MONITOR" 3 detik (atau tekan ESC / q) -> keluar
    - Tekan s -> simpan screenshot

Contoh:
    python3 enviro_hmi.py                 # fullscreen di Pi
    python3 enviro_hmi.py --windowed      # mode jendela (untuk tes)
    python3 enviro_hmi.py --demo --windowed   # data palsu, tanpa servis
    python3 enviro_hmi.py --cmd "ssh pi@raspberrypi.local journalctl -u enviro-monitor.service -f -o cat -n 300"
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import random
import re
import shlex
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from typing import Deque, Dict, List, Optional, Tuple

import pygame

# ============================================================
# KONFIGURASI TAMPILAN
# ============================================================
W, H = 800, 480

COLOR = {
    "bg": (13, 17, 23),
    "card": (24, 31, 40),
    "card_hi": (34, 43, 55),
    "line": (44, 54, 68),
    "text": (230, 237, 243),
    "muted": (139, 152, 165),
    "good": (46, 204, 113),
    "warn": (241, 196, 15),
    "bad": (231, 76, 60),
    "accent": (63, 169, 245),
    "off": (95, 105, 118),
}

# (key, label, satuan, digit desimal, ambang (waspada, bahaya) atau None)
# Ambang bersifat INDIKATIF, silakan disesuaikan.
#   PM2.5 / PM10 : batas kategori ISPU (baik / sedang / tidak sehat)
#   CO2          : pedoman kualitas udara dalam ruang (1000 / 2000 ppm)
#   CO, NO2, SO2 : kira-kira batas paparan jangka pendek
METRICS: List[Tuple[str, str, str, int, Optional[Tuple[float, float]]]] = [
    ("pm25", "PM2.5", "µg/m³", 1, (15.5, 55.4)),
    ("pm10", "PM10", "µg/m³", 1, (50.0, 150.0)),
    ("co2", "CO2", "ppm", 0, (1000.0, 2000.0)),
    ("co", "CO", "ppm", 1, (9.0, 35.0)),
    ("no2", "NO2", "ppm", 2, (0.1, 1.0)),
    ("so2", "SO2", "ppm", 2, (0.5, 2.0)),
    ("temp", "Suhu", "°C", 1, None),
    ("hum", "Kelembapan", "%RH", 1, None),
    ("press", "Tekanan", "hPa", 1, None),
    ("fan", "Kipas", "", 0, None),
]
METRIC_INFO = {m[0]: m for m in METRICS}


# ============================================================
# STATE & PARSER
# ============================================================
NUM = r"([-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?|None|nan|inf)"
SEPARATOR = re.compile(r"^={10,}\s*$")
PATTERNS = [
    ("timestamp", re.compile(r"^Timestamp:\s*(\S+)")),
    ("sps30", re.compile(rf"^SPS30\s*->\s*PM2\.5:\s*{NUM}\s*\|\s*PM10:\s*{NUM}")),
    ("mics", re.compile(rf"^MiCS\s*->\s*CO:\s*{NUM}\s*ppm\s*\|\s*NO2:\s*{NUM}")),
    ("mq136", re.compile(rf"^MQ-136\s*->\s*SO2:\s*{NUM}\s*ppm\s*\|\s*Volt:\s*{NUM}")),
    ("mg811", re.compile(rf"^MG-811\s*->\s*CO2:\s*{NUM}\s*ppm\s*\|\s*Volt:\s*{NUM}")),
    ("sht41", re.compile(rf"^SHT41\s*->\s*{NUM}\s*C\s*\|\s*{NUM}\s*%")),
    ("bmp280", re.compile(rf"^BMP280\s*->\s*{NUM}\s*hPa(?:\s*\|\s*{NUM}\s*C)?")),
    ("pwm", re.compile(r"^PWM\s*->\s*(ON|OFF)\s*\((\d+)%\)")),
    ("api", re.compile(r"^API\s*->\s*(.*?)\s*\|\s*antrean lokal:\s*(\d+)")),
]
LOG_LINE = re.compile(r"^\[(INFO|WARNING|ERROR|CRITICAL)\]\s*(.*)")
PWM_LOG = re.compile(r"PWM GPIO \d+:\s*(ON|OFF)\s*\((\d+)%\)")
INFO_KEYWORDS = ("pulih", "Terkirim", "restart", "Sistem Monitoring Berjalan", "Menerima sinyal stop")


def to_float(text: Optional[str]) -> Optional[float]:
    if text is None or text in ("None", "nan", "inf"):
        return None
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


class State:
    def __init__(self, history_len: int) -> None:
        self.values: Dict[str, Optional[float]] = {m[0]: None for m in METRICS}
        self.history: Dict[str, Deque[Optional[float]]] = {
            m[0]: deque(maxlen=history_len) for m in METRICS
        }
        # Nilai valid terakhir (dipakai saat pembacaan terbaru None, mis. SPS30 gagal)
        self.last_valid: Dict[str, Tuple[float, float]] = {}
        self.volts: Dict[str, Optional[float]] = {"so2": None, "co2": None}
        self.bmp_temp: Optional[float] = None
        self.data_time: Optional[datetime] = None   # waktu dari baris Timestamp
        self.arrival: Optional[float] = None         # monotonic saat blok diterima
        self.fan_on: Optional[bool] = None
        self.fan_duty: int = 0
        self.api_text: Optional[str] = None
        self.queue_count: Optional[int] = None
        self.events: Deque[Tuple[str, str, str]] = deque(maxlen=60)
        self.source_msg = "Menghubungkan ke journal..."
        self.source_ok = False
        self.service_state = "?"
        self.blocks = 0
        self.lock = threading.Lock()

    def add_event(self, level: str, text: str) -> None:
        self.events.append((datetime.now().strftime("%H:%M:%S"), level, text))


class Parser:
    """Mengubah baris output enviro_node.py menjadi State."""

    def __init__(self, state: State) -> None:
        self.state = state
        self.pending: Dict[str, Optional[float]] = {}
        self.pending_time: Optional[datetime] = None

    def feed(self, raw_line: str) -> None:
        line = raw_line.strip()
        if not line:
            return
        st = self.state

        if SEPARATOR.match(line):
            if self.pending:
                self._commit()
            return

        log = LOG_LINE.match(line)
        if log:
            level, text = log.groups()
            pwm = PWM_LOG.search(text)
            if pwm:
                st.fan_on = pwm.group(1) == "ON"
                st.fan_duty = int(pwm.group(2))
            elif level in ("WARNING", "ERROR", "CRITICAL"):
                st.add_event(level, text)
            elif any(k in text for k in INFO_KEYWORDS):
                st.add_event("INFO", text)
            return

        if line.startswith("Traceback") or "Error:" in line and not line.startswith(("SPS30", "MiCS")):
            st.add_event("ERROR", line)
            return
        if line.startswith("Hint:") or "not seeing messages" in line or "No journal files" in line:
            st.add_event("ERROR", "Tidak bisa membaca journal: user perlu grup 'adm' atau 'systemd-journal'")
            return

        for name, pattern in PATTERNS:
            match = pattern.match(line)
            if not match:
                continue
            g = match.groups()
            p = self.pending
            if name == "timestamp":
                try:
                    self.pending_time = datetime.fromisoformat(g[0])
                except ValueError:
                    self.pending_time = None
                p["_ts"] = 1.0
            elif name == "sps30":
                p["pm25"], p["pm10"] = to_float(g[0]), to_float(g[1])
            elif name == "mics":
                p["co"], p["no2"] = to_float(g[0]), to_float(g[1])
            elif name == "mq136":
                p["so2"], p["_so2v"] = to_float(g[0]), to_float(g[1])
            elif name == "mg811":
                p["co2"], p["_co2v"] = to_float(g[0]), to_float(g[1])
            elif name == "sht41":
                p["temp"], p["hum"] = to_float(g[0]), to_float(g[1])
            elif name == "bmp280":
                p["press"] = to_float(g[0])
                p["_bmpt"] = to_float(g[1]) if len(g) > 1 else None
            elif name == "pwm":
                p["fan"] = float(g[1])
                p["_fan_on"] = 1.0 if g[0] == "ON" else 0.0
            elif name == "api":
                st.api_text = g[0]
                st.queue_count = int(g[1])
            return

    def _commit(self) -> None:
        st, p = self.state, self.pending
        with st.lock:
            for key, *_ in METRICS:
                if key in p:
                    st.values[key] = p[key]
                    st.history[key].append(p[key])
                    if p[key] is not None:
                        st.last_valid[key] = (p[key], time.monotonic())
            if "_so2v" in p:
                st.volts["so2"] = p["_so2v"]
            if "_co2v" in p:
                st.volts["co2"] = p["_co2v"]
            if "_bmpt" in p:
                st.bmp_temp = p["_bmpt"]
            if "_fan_on" in p:
                st.fan_on = p["_fan_on"] == 1.0
                st.fan_duty = int(p.get("fan") or 0)
            if self.pending_time:
                st.data_time = self.pending_time
            st.arrival = time.monotonic()
            st.blocks += 1
        self.pending = {}
        self.pending_time = None


# ============================================================
# SUMBER DATA (journalctl / demo) + STATUS SERVIS
# ============================================================
class CommandSource(threading.Thread):
    """Menjalankan journalctl -f dan mengirim setiap baris ke antrean."""

    def __init__(self, cmd: List[str], lines: "queue.Queue[str]", state: State) -> None:
        super().__init__(daemon=True)
        self.cmd, self.lines, self.state = cmd, lines, state
        self.proc: Optional[subprocess.Popen] = None
        self.stopping = threading.Event()

    def run(self) -> None:
        while not self.stopping.is_set():
            try:
                self.proc = subprocess.Popen(
                    self.cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, bufsize=1, errors="replace",
                )
            except (FileNotFoundError, PermissionError) as exc:
                self.state.source_ok = False
                self.state.source_msg = f"Gagal menjalankan {self.cmd[0]}: {exc}"
                self.stopping.wait(5)
                continue
            self.state.source_ok = True
            self.state.source_msg = "Membaca journal"
            assert self.proc.stdout is not None
            for line in self.proc.stdout:
                if self.stopping.is_set():
                    break
                self.lines.put(line)
            code = self.proc.wait()
            if self.stopping.is_set():
                break
            self.state.source_ok = False
            self.state.source_msg = f"journalctl berhenti (kode {code}), mencoba lagi..."
            self.stopping.wait(3)

    def stop(self) -> None:
        self.stopping.set()
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()


class DemoSource(threading.Thread):
    """Menghasilkan baris dengan format persis seperti enviro_node.py."""

    def __init__(self, lines: "queue.Queue[str]", state: State, interval: float = 2.0) -> None:
        super().__init__(daemon=True)
        self.lines, self.state, self.interval = lines, state, interval
        self.stopping = threading.Event()

    def run(self) -> None:
        self.state.source_ok = True
        self.state.source_msg = "MODE DEMO (data palsu)"
        pm25, co2, temp, hum, press = 25.0, 480.0, 26.0, 70.0, 955.0
        fan_on, fan_switch, queue_n, offline_until = False, time.monotonic(), 0, 0.0
        emit = self.lines.put
        emit("[INFO] Sistem Monitoring Berjalan. Device: node-demo | Interval Sensor: 2s\n")
        while not self.stopping.is_set():
            now = time.monotonic()
            if now - fan_switch >= 10:
                fan_on, fan_switch = not fan_on, now
                emit(f"[INFO] PWM GPIO 5: {'ON (40%)' if fan_on else 'OFF (0%)'}\n")
            pm25 = max(2, pm25 + random.gauss(0, 2.5) + (25 - pm25) * 0.05)
            co2 = max(400, co2 + random.gauss(0, 15) + (480 - co2) * 0.05)
            temp += random.gauss(0, 0.05) + (26 - temp) * 0.02
            hum += random.gauss(0, 0.3) + (70 - hum) * 0.02
            press += random.gauss(0, 0.05) + (955 - press) * 0.02
            sps_ok = random.random() > 0.08
            if not sps_ok:
                emit("[WARNING] SPS30 gagal dibaca (error I2C: OSError: [Errno 121] Remote I/O error)\n")
            if random.random() < 0.01:
                offline_until = now + 12
            offline = now < offline_until
            queue_n = queue_n + 1 if offline else 0
            if offline and queue_n == 1:
                emit("[WARNING] Gagal kirim: tidak bisa terhubung: [Errno -3] Temporary failure in name resolution\n")
            if not offline and queue_n == 0 and random.random() < 0.02:
                emit("[INFO] Koneksi ke server pulih\n")
            ts = datetime.now().isoformat(timespec="seconds")
            pm25_s = f"{pm25:.2f}" if sps_ok else "None"
            pm10_s = f"{pm25 * 1.25:.2f}" if sps_ok else "None"
            co = max(0.0, random.gauss(2, 1.5))
            api = (f"GAGAL (tidak bisa terhubung), coba lagi 5 dtk" if offline
                   else f"OK, terakhir terkirim {datetime.now():%H:%M:%S}")
            block = [
                "=" * 65, "          ENVIRONMENT MONITORING SYSTEM", "=" * 65,
                f"Timestamp: {ts}",
                f"SPS30  -> PM2.5: {pm25_s} | PM10: {pm10_s} ug/m3",
                f"MiCS   -> CO: {co:.1f} ppm | NO2: {max(0, random.gauss(0.05, 0.03)):.2f} ppm",
                f"MQ-136 -> SO2: {max(0, random.gauss(0.4, 0.1)):.1f} ppm | Volt: 0.161 V",
                f"MG-811 -> CO2: {co2:.1f} ppm | Volt: {2.6 - 0.26 * math.log10(co2 / 400):.3f} V",
                f"SHT41  -> {temp:.2f} C | {hum:.1f} %",
                f"BMP280 -> {press:.2f} hPa | {temp + 0.8:.2f} C",
                f"PWM    -> {'ON (40%)' if fan_on else 'OFF (0%)'}",
                f"API    -> {api} | antrean lokal: {queue_n} data",
                "=" * 65,
            ]
            for line in block:
                emit(line + "\n")
            self.stopping.wait(self.interval)

    def stop(self) -> None:
        self.stopping.set()


class ServiceWatcher(threading.Thread):
    """Cek `systemctl is-active <unit>` setiap 5 detik."""

    def __init__(self, unit: str, state: State) -> None:
        super().__init__(daemon=True)
        self.unit, self.state = unit, state
        self.stopping = threading.Event()

    def run(self) -> None:
        while not self.stopping.is_set():
            try:
                out = subprocess.run(
                    ["systemctl", "is-active", self.unit],
                    capture_output=True, text=True, timeout=3,
                )
                self.state.service_state = (out.stdout.strip() or "unknown")
            except (FileNotFoundError, subprocess.TimeoutExpired):
                self.state.service_state = "unknown"
            self.stopping.wait(5)

    def stop(self) -> None:
        self.stopping.set()


# ============================================================
# TAMPILAN
# ============================================================
def status_color(key: str, value: Optional[float]) -> Tuple[int, int, int]:
    if value is None:
        return COLOR["off"]
    limits = METRIC_INFO[key][4]
    if not limits:
        return COLOR["accent"]
    warn, bad = limits
    if value >= bad:
        return COLOR["bad"]
    if value >= warn:
        return COLOR["warn"]
    return COLOR["good"]


def status_word(key: str, value: Optional[float]) -> str:
    c = status_color(key, value)
    return {COLOR["good"]: "BAIK", COLOR["warn"]: "SEDANG", COLOR["bad"]: "TINGGI",
            COLOR["off"]: "NO DATA"}.get(c, "")


def fmt_value(key: str, value: Optional[float]) -> str:
    if value is None:
        return "--"
    digits = METRIC_INFO[key][3]
    if abs(value) >= 10000:
        return f"{value:,.0f}".replace(",", ".")
    return f"{value:.{digits}f}"


def fmt_age(seconds: float) -> str:
    seconds = int(max(0, seconds))
    if seconds < 60:
        return f"{seconds} dtk"
    if seconds < 3600:
        return f"{seconds // 60} mnt"
    return f"{seconds // 3600} jam"


class HMI:
    def __init__(self, screen: pygame.Surface, state: State, stale_after: float, demo: bool) -> None:
        self.screen, self.state = screen, state
        self.stale_after = stale_after
        self.demo = demo
        self.detail: Optional[str] = None
        self.card_rects: Dict[str, pygame.Rect] = {}
        self.title_rect = pygame.Rect(0, 0, 260, 48)
        self.press_start: Optional[float] = None
        F = pygame.font.Font
        self.f_title = F(None, 30)
        self.f_head = F(None, 24)
        self.f_label = F(None, 24)
        self.f_value = F(None, 54)
        self.f_value_s = F(None, 42)
        self.f_unit = F(None, 22)
        self.f_small = F(None, 20)
        self.f_big = F(None, 110)

    # ---------- helpers ----------
    def text(self, font, txt, color, pos, anchor="topleft") -> pygame.Rect:
        surf = font.render(txt, True, color)
        rect = surf.get_rect(**{anchor: pos})
        self.screen.blit(surf, rect)
        return rect

    def pill(self, txt, color, right_x, y) -> int:
        surf = self.f_small.render(txt, True, COLOR["bg"])
        w = surf.get_width() + 18
        rect = pygame.Rect(right_x - w, y, w, 26)
        pygame.draw.rect(self.screen, color, rect, border_radius=13)
        self.screen.blit(surf, surf.get_rect(center=rect.center))
        return rect.left - 8

    def data_age(self) -> Optional[float]:
        st = self.state
        if st.data_time is not None:
            return (datetime.now() - st.data_time).total_seconds()
        if st.arrival is not None:
            return time.monotonic() - st.arrival
        return None

    def is_stale(self) -> bool:
        age = self.data_age()
        return age is None or age > self.stale_after

    def sparkline(self, rect: pygame.Rect, values, color, width=2, grid=False) -> None:
        pts = list(values)
        nums = [v for v in pts if v is not None]
        if len(nums) < 2:
            return
        lo, hi = min(nums), max(nums)
        if hi - lo < 1e-9:
            lo, hi = lo - 1, hi + 1
        if grid:
            for i in range(5):
                y = rect.top + i * rect.height / 4
                pygame.draw.line(self.screen, COLOR["line"], (rect.left, y), (rect.right, y), 1)
        n = len(pts)
        step = rect.width / max(1, n - 1)
        segment: List[Tuple[float, float]] = []
        for i, v in enumerate(pts):
            if v is None:
                if len(segment) > 1:
                    pygame.draw.lines(self.screen, color, False, segment, width)
                segment = []
                continue
            x = rect.left + i * step
            y = rect.bottom - (v - lo) / (hi - lo) * rect.height
            segment.append((x, y))
        if len(segment) > 1:
            pygame.draw.lines(self.screen, color, False, segment, width)
        elif len(segment) == 1:
            pygame.draw.circle(self.screen, color, segment[0], 2)

    # ---------- header & footer ----------
    def draw_header(self) -> None:
        st = self.state
        pygame.draw.rect(self.screen, COLOR["card"], (0, 0, W, 48))
        self.text(self.f_title, "ENVIRO MONITOR", COLOR["text"], (14, 14))
        if self.press_start is not None:
            held = time.monotonic() - self.press_start
            pygame.draw.rect(self.screen, COLOR["bad"], (14, 42, min(1, held / 3) * 200, 3))
        self.text(self.f_head, datetime.now().strftime("%H:%M:%S"), COLOR["muted"], (300, 24), "midleft")

        x = W - 10
        # Status data (umur data terakhir)
        age = self.data_age()
        if age is None:
            x = self.pill("MENUNGGU DATA", COLOR["off"], x, 11)
        elif age > self.stale_after:
            x = self.pill(f"DATA TERLAMBAT {fmt_age(age)}", COLOR["warn"], x, 11)
        else:
            x = self.pill("DATA LIVE", COLOR["good"], x, 11)

        # Status upload API
        api = st.api_text or ""
        q = st.queue_count
        if api.startswith("OK"):
            x = self.pill(f"API ONLINE · antre {q}", COLOR["good"], x, 11)
        elif api.startswith("GAGAL"):
            x = self.pill(f"API OFFLINE · antre {q}", COLOR["bad"], x, 11)
        elif api:
            x = self.pill(f"API {api.split()[0].upper()}", COLOR["off"], x, 11)

        # Status servis systemd
        if not self.demo:
            svc = st.service_state
            color = COLOR["good"] if svc == "active" else (COLOR["off"] if svc in ("?", "unknown") else COLOR["bad"])
            label = {"active": "SERVIS JALAN", "inactive": "SERVIS MATI", "failed": "SERVIS GAGAL",
                     "activating": "SERVIS START"}.get(svc, f"SERVIS {svc.upper()}")
            self.pill(label, color, x, 11)

    def draw_footer(self) -> None:
        st = self.state
        top = 408
        pygame.draw.rect(self.screen, COLOR["card"], (0, top, W, H - top))
        if not st.source_ok:
            self.text(self.f_small, st.source_msg, COLOR["bad"], (12, top + 8))
        else:
            info = []
            if st.data_time:
                info.append(f"Data terakhir {st.data_time:%H:%M:%S}")
            if st.bmp_temp is not None:
                info.append(f"Suhu BMP280 {st.bmp_temp:.1f} °C")
            if st.volts["co2"] is not None:
                info.append(f"V MG-811 {st.volts['co2']:.3f} V")
            if st.volts["so2"] is not None:
                info.append(f"V MQ-136 {st.volts['so2']:.3f} V")
            self.text(self.f_small, "   ·   ".join(info) or st.source_msg, COLOR["muted"], (12, top + 8))

        events = list(st.events)[-2:]
        if not events:
            self.text(self.f_small, "Tidak ada peringatan", COLOR["muted"], (12, top + 32))
        for i, (t, level, msg) in enumerate(reversed(events)):
            color = {"ERROR": COLOR["bad"], "CRITICAL": COLOR["bad"],
                     "WARNING": COLOR["warn"]}.get(level, COLOR["good"])
            line = f"{t}  {msg}"
            while self.f_small.size(line)[0] > W - 24 and len(line) > 10:
                line = line[:-4] + "..."
            self.text(self.f_small, line, color, (12, top + 30 + i * 21))

    # ---------- dashboard ----------
    def draw_card(self, key: str, rect: pygame.Rect, stale: bool) -> None:
        st = self.state
        _, label, unit, _, _ = METRIC_INFO[key]
        value = st.values.get(key)
        pygame.draw.rect(self.screen, COLOR["card"], rect, border_radius=10)
        held = False

        if key == "fan":
            on = st.fan_on
            color = COLOR["accent"] if on else COLOR["off"]
            big = "--" if on is None else ("ON" if on else "OFF")
            sub = f"duty {st.fan_duty}%" if on is not None else "GPIO 5"
        else:
            if value is None and key in st.last_valid:
                # Pakai nilai valid terakhir supaya kartu tidak berkedip "--"
                old_value, when = st.last_valid[key]
                if time.monotonic() - when <= self.stale_after:
                    value, held = old_value, True
            color = status_color(key, None if stale else value)
            big = fmt_value(key, value)
            sub = f"{unit} (terakhir)" if held else unit
            if held:
                color = tuple(int(c * 0.6) for c in color)

        pygame.draw.rect(self.screen, color, (rect.left, rect.top + 10, 4, rect.height - 20), border_radius=2)
        self.text(self.f_label, label, COLOR["muted"], (rect.left + 14, rect.top + 12))
        if key != "fan" and METRIC_INFO[key][4]:
            word = status_word(key, None if stale else value)
            self.text(self.f_small, word, color, (rect.right - 10, rect.top + 14), "topright")

        font = self.f_value if self.f_value.size(big)[0] < rect.width - 24 else self.f_value_s
        value_color = COLOR["muted"] if (stale or (key != "fan" and (value is None or held))) else COLOR["text"]
        if key == "fan" and on is not None:
            value_color = COLOR["text"]
        self.text(font, big, value_color, (rect.centerx, rect.top + 72), "center")
        sub_font = self.f_unit if self.f_unit.size(sub)[0] <= rect.width - 12 else self.f_small
        self.text(sub_font, sub, COLOR["muted"], (rect.centerx, rect.top + 104), "center")

        spark = pygame.Rect(rect.left + 12, rect.bottom - 42, rect.width - 24, 30)
        self.sparkline(spark, st.history[key], color)

    def draw_dashboard(self) -> None:
        stale = self.is_stale()
        cols, rows, gap, top, bottom = 5, 2, 8, 56, 400
        cw = (W - gap * (cols + 1)) // cols
        ch = (bottom - top - gap * (rows - 1)) // rows
        self.card_rects.clear()
        for i, (key, *_rest) in enumerate(METRICS):
            r, c = divmod(i, cols)
            rect = pygame.Rect(gap + c * (cw + gap), top + r * (ch + gap), cw, ch)
            self.card_rects[key] = rect
            self.draw_card(key, rect, stale)

    # ---------- detail ----------
    def draw_detail(self, key: str) -> None:
        st = self.state
        _, label, unit, digits, limits = METRIC_INFO[key]
        value = st.values.get(key)
        hist = list(st.history[key])
        nums = [v for v in hist if v is not None]
        color = COLOR["accent"] if key == "fan" else status_color(key, value)

        panel = pygame.Rect(8, 56, W - 16, 344)
        pygame.draw.rect(self.screen, COLOR["card"], panel, border_radius=10)
        self.text(self.f_title, f"{label}  ({unit})" if unit else label, COLOR["muted"], (24, 68))
        big = fmt_value(key, value) if key != "fan" else ("ON" if st.fan_on else "OFF")
        self.text(self.f_big, big, COLOR["text"], (24, 96))
        if limits:
            self.text(self.f_head, status_word(key, value), color, (28, 176))
            self.text(self.f_small, f"Waspada ≥ {limits[0]:g}   Bahaya ≥ {limits[1]:g}",
                      COLOR["muted"], (28, 204))

        if nums:
            stats = [("MIN", min(nums)), ("RATA2", sum(nums) / len(nums)), ("MAX", max(nums))]
            for i, (name, v) in enumerate(stats):
                x = W - 40 - (2 - i) * 130
                self.text(self.f_small, name, COLOR["muted"], (x, 74), "topright")
                self.text(self.f_head, f"{v:.{digits}f}", COLOR["text"], (x, 96), "topright")
            self.text(self.f_small, f"{len(nums)} titik data terakhir", COLOR["muted"], (W - 40, 130), "topright")

        chart = pygame.Rect(70, 232, W - 110, 128)
        if len(nums) >= 2:
            lo, hi = min(nums), max(nums)
            self.text(self.f_small, f"{hi:.{digits}f}", COLOR["muted"], (chart.left - 8, chart.top), "topright")
            self.text(self.f_small, f"{lo:.{digits}f}", COLOR["muted"], (chart.left - 8, chart.bottom), "bottomright")
            self.sparkline(chart, hist, color, width=3, grid=True)
        else:
            self.text(self.f_head, "Belum cukup data untuk grafik", COLOR["muted"], chart.center, "center")
        self.text(self.f_small, "Ketuk di mana saja untuk kembali", COLOR["muted"], (W // 2, 392), "midbottom")

    # ---------- main draw & input ----------
    def draw(self) -> None:
        self.screen.fill(COLOR["bg"])
        self.draw_header()
        if self.detail:
            self.draw_detail(self.detail)
        else:
            self.draw_dashboard()
        self.draw_footer()

    def on_press(self, pos) -> None:
        if self.title_rect.collidepoint(pos):
            self.press_start = time.monotonic()

    def on_release(self, pos) -> None:
        self.press_start = None
        if self.detail:
            self.detail = None
            return
        for key, rect in self.card_rects.items():
            if rect.collidepoint(pos):
                self.detail = key
                return

    def exit_requested(self) -> bool:
        return self.press_start is not None and time.monotonic() - self.press_start >= 3


# ============================================================
# MAIN
# ============================================================
def main() -> None:
    parser = argparse.ArgumentParser(description="HMI pygame untuk Enviro Monitor")
    parser.add_argument("--unit", default="enviro-monitor.service", help="nama servis systemd")
    parser.add_argument("--cmd", help="perintah sumber data kustom (default: journalctl -u UNIT -f -o cat)")
    parser.add_argument("--backlog", type=int, default=300, help="jumlah baris journal lama yang dibaca saat start")
    parser.add_argument("--demo", action="store_true", help="pakai data palsu (tanpa servis)")
    parser.add_argument("--windowed", action="store_true", help="mode jendela, bukan fullscreen")
    parser.add_argument("--stale", type=float, default=15.0, help="detik sebelum data dianggap terlambat")
    parser.add_argument("--history", type=int, default=300, help="jumlah titik data untuk grafik")
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--snapshot", help=argparse.SUPPRESS)          # untuk pengujian
    parser.add_argument("--snapshot-after", type=float, default=5, help=argparse.SUPPRESS)
    parser.add_argument("--snapshot-detail", help=argparse.SUPPRESS)
    args = parser.parse_args()

    state = State(args.history)
    lines: "queue.Queue[str]" = queue.Queue()
    feeder = Parser(state)

    if args.demo:
        source = DemoSource(lines, state)
        watcher = None
    else:
        cmd = shlex.split(args.cmd) if args.cmd else [
            "journalctl", "-u", args.unit, "-f", "-o", "cat", "-n", str(args.backlog), "--no-pager",
        ]
        source = CommandSource(cmd, lines, state)
        watcher = ServiceWatcher(args.unit, state)
        watcher.start()
    source.start()

    pygame.init()
    flags = 0 if args.windowed else pygame.FULLSCREEN
    screen = pygame.display.set_mode((W, H), flags)
    pygame.display.set_caption("Enviro Monitor HMI")
    if not args.windowed:
        pygame.mouse.set_visible(False)  # touchscreen: sembunyikan kursor

    hmi = HMI(screen, state, args.stale, args.demo)
    clock = pygame.time.Clock()
    started = time.monotonic()
    running = True

    try:
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_s:
                        name = f"hmi_{datetime.now():%Y%m%d_%H%M%S}.png"
                        pygame.image.save(screen, name)
                        state.add_event("INFO", f"Screenshot disimpan: {name}")
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    hmi.on_press(event.pos)
                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    hmi.on_release(event.pos)

            # Proses semua baris baru (maks 2000 per frame agar UI tetap responsif)
            for _ in range(2000):
                try:
                    feeder.feed(lines.get_nowait())
                except queue.Empty:
                    break

            if hmi.exit_requested():
                running = False

            if args.snapshot and time.monotonic() - started >= args.snapshot_after:
                if args.snapshot_detail:
                    hmi.detail = args.snapshot_detail
                hmi.draw()
                pygame.image.save(screen, args.snapshot)
                running = False
                continue

            hmi.draw()
            pygame.display.flip()
            clock.tick(args.fps)
    finally:
        source.stop()
        if watcher:
            watcher.stop()
        pygame.quit()


if __name__ == "__main__":
    main()
