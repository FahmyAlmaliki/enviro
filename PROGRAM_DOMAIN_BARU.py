#!/usr/bin/env python3
"""Raspberry Pi Environment Monitoring + Robust Enviro Monitor Ingest + PWM Control.

Membaca sensor (SPS30, MiCS-4514, MQ-136, MG-811, SHT41, BMP280) via I2C Bus 3,
mengkalibrasi MQ-136 (SO2) dan MG-811 (CO2) dari Voltage ke PPM,
menyalakan kipas (PWM GPIO 5) dengan siklus ON 10 dtk / OFF 0,5 dtk, dan mengirim data ke
https://enviro.ws2iotub.my.id/enviro/api/ingest.

Alur data (store-and-forward):
  1. Setiap pembacaan SELALU ditulis ke CSV lokal (arsip permanen).
  2. Payload API dimasukkan dulu ke antrean lokal SQLite (outbox).
  3. Thread uploader mengirim isi outbox ke API di latar belakang:
       - berhasil -> data dihapus dari outbox
       - gagal    -> data TETAP di outbox dan dicoba lagi (backoff)
  Loop sensor dan kipas tidak pernah tertahan menunggu jaringan.
"""

from __future__ import annotations

import argparse
import csv
import http.client
import json
import logging
import math
import os
import signal
import socket
import sqlite3
import ssl
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib import error, request

# ============================================================
# HARDWARE LIBRARIES
# ============================================================
import smbus2
from adafruit_extended_bus import ExtendedI2C as I2C

# ADS1115
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15 import ads1x15
from adafruit_ads1x15.analog_in import AnalogIn

# SHT41 and BMP280
import adafruit_sht4x
import adafruit_bmp280

# SPS30
from sensirion_i2c_driver import LinuxI2cTransceiver, I2cConnection, CrcCalculator
from sensirion_driver_adapters.i2c_adapter.i2c_channel import I2cChannel
from sensirion_i2c_sps30.device import Sps30Device
from sensirion_i2c_sps30.commands import OutputFormat

# GPIO PWM
from gpiozero import PWMOutputDevice

# ============================================================
# CONFIGURATION & CONSTANTS
# ============================================================
# Semua file lokal disimpan di folder script, bukan folder tempat
# program dijalankan (penting saat dijalankan lewat systemd/cron).
BASE_DIR = Path(__file__).resolve().parent


def local_path(value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else BASE_DIR / path


I2C_BUS_NUMBER = 3
I2C_DEVICE = f"/dev/i2c-{I2C_BUS_NUMBER}"

SPS30_ADDRESS = 0x69
MICS_ADDRESS = 0x75
ADS_ADDRESS = 0x48
SHT41_ADDRESS = 0x44
BMP280_ADDRESS = 0x76

LOG_FILE = local_path("environment_monitoring.csv")

# MiCS-4514
MICS_WARMUP_SECONDS = 10  # Ubah ke 180 detik jika untuk produksi lapangan
MICS_CALIBRATION_SAMPLES = 10
ADS_GAIN = 1

# --- KALIBRASI MG-811 (CO2) ---
# Sifat: Semakin tinggi CO2, tegangan semakin TURUN
MG811_V400 = 2.6    # Tegangan (Volt) di udara bersih (CO2 ~400 ppm). Sesuaikan dengan multitester!
MG811_DELTA = 0.26  # Penurunan tegangan per dekade konsentrasi gas

# --- KALIBRASI MQ-136 (SO2) ---
# Sifat: Semakin tinggi SO2, tegangan semakin NAIK (karena resistansi Rs turun)
MQ136_VC = 5.0      # Tegangan input modul sensor (Biasanya 5V)
MQ136_RL = 20.0     # Nilai resistor Load (RL) pada modul dalam kOhm (Standar 20kOhm)
MQ136_R0 = 42.0     # Resistansi sensor (Rs) di udara bersih dalam kOhm. Sesuaikan nilai ini saat kalibrasi!
MQ136_A = 40.44     # Konstanta pengali datasheet untuk SO2
MQ136_B = -1.086    # Eksponen pembagi datasheet untuk SO2

# --- PWM GPIO (KIPAS) ---
PWM_PIN = 5
PWM_FREQ = 3000
PWM_ON_DUTY = 60      # Duty cycle kipas saat ON (persen)

# Siklus kipas: ON selama FAN_ON_SECONDS, lalu OFF sebentar FAN_OFF_SECONDS, ulangi
FAN_ON_SECONDS = 10.0
FAN_OFF_SECONDS = 0.5

LOG = logging.getLogger("enviro-pi")


def load_env_file(filepath: str = "node.env") -> None:
    """Membaca node.env ke os.environ (variabel sistem tetap diutamakan)."""
    env_path = BASE_DIR / filepath
    if not env_path.is_file():
        return
    with env_path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            os.environ.setdefault(key.strip(), value.strip().strip("'").strip('"'))


load_env_file("node.env")

# --- Enviro Monitor API (server baru) ---
ENVIRO_BASE_URL = os.getenv("ENVIRO_BASE_URL", "https://enviro.ws2iotub.my.id/enviro").rstrip("/")
ENVIRO_URL = os.getenv("ENVIRO_URL", f"{ENVIRO_BASE_URL}/api/ingest")
OLD_SERVER_HOST = "devel-ai.ub.ac.id"

# Sensor Globals
smbus = None
i2c = None
sps30 = None
sps30_transceiver = None
ads = None
mq136 = None
mg811 = None
sht41 = None
bmp280 = None
mics_ready = False
mics_r0_ox = None
mics_r0_red = None

pwm = None
fan_cycler = None

CSV_HEADER = [
    "timestamp",
    "pm1_0", "pm2_5", "pm4_0", "pm10_0", "nc0_5", "nc1_0", "nc2_5", "nc4_0", "nc10_0", "typical_particle_size",
    "mics_ox_adc", "mics_red_adc", "mics_power", "mics_ratio_ox", "mics_ratio_red",
    "co_ppm", "ch4_ppm", "ethanol_ppm", "h2_ppm", "nh3_ppm", "no2_ppm",
    "mq136_raw", "mq136_voltage", "so2_ppm",
    "mg811_raw", "mg811_voltage", "co2_ppm",
    "sht41_temperature", "sht41_humidity",
    "bmp280_temperature", "bmp280_pressure", "bmp280_altitude"
]


# ============================================================
# DATACLASS PAYLOAD
# ============================================================
def _clean_number(value: Any) -> Optional[float]:
    """Buang None / NaN / inf supaya JSON valid dan tidak ditolak server."""
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return round(number, 2)


@dataclass
class Reading:
    gases: Dict[str, Any] = field(default_factory=dict)
    sps30: Dict[str, Any] = field(default_factory=dict)
    extra: Dict[str, Any] = field(default_factory=dict)
    timestamp: datetime = field(default_factory=lambda: datetime.now(timezone.utc))

    @staticmethod
    def _clean(values: Dict[str, Any]) -> Dict[str, float]:
        cleaned = {key: _clean_number(value) for key, value in values.items()}
        return {key: value for key, value in cleaned.items() if value is not None}

    def is_empty(self) -> bool:
        return not (self._clean(self.gases) or self._clean(self.sps30) or self._clean(self.extra))

    def to_payload(self, device_id: str) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "device_id": device_id,
            # Waktu pengukuran asli ikut disimpan, jadi data yang terkirim
            # belakangan (setelah offline) tetap muncul di jam yang benar.
            "timestamp": self.timestamp.astimezone(timezone.utc)
            .isoformat(timespec="milliseconds")
            .replace("+00:00", "Z"),
            "gases": self._clean(self.gases),
            "sps30": self._clean(self.sps30),
        }
        payload.update(self._clean(self.extra))
        return payload


# ============================================================
# ANTREAN LOKAL (OUTBOX SQLITE)
# ============================================================
def _now_utc() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


class Outbox:
    """Antrean lokal untuk data yang belum berhasil dikirim ke API.

    SQLite (mode WAL) tahan mati listrik dan tidak menulis ulang seluruh file
    setiap pembacaan. Data yang ditolak permanen oleh server (HTTP 400/422)
    dipindah ke tabel `rejected`, bukan dibuang.
    """

    def __init__(self, path: Path, max_rows: int = 200000) -> None:
        self.path = Path(path)
        self.max_rows = max(1, int(max_rows))
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._adds = 0
        self._conn = sqlite3.connect(str(self.path), timeout=30, check_same_thread=False)
        with self._lock:
            self._conn.execute("PRAGMA journal_mode=WAL")
            self._conn.execute("PRAGMA synchronous=NORMAL")
            self._conn.executescript(
                """
                CREATE TABLE IF NOT EXISTS outbox (
                    id         INTEGER PRIMARY KEY AUTOINCREMENT,
                    created_at TEXT    NOT NULL,
                    payload    TEXT    NOT NULL,
                    attempts   INTEGER NOT NULL DEFAULT 0,
                    last_error TEXT
                );
                CREATE TABLE IF NOT EXISTS rejected (
                    id          INTEGER PRIMARY KEY,
                    created_at  TEXT,
                    rejected_at TEXT,
                    payload     TEXT,
                    error       TEXT
                );
                """
            )
            self._conn.commit()

    @staticmethod
    def _marks(ids: List[int]) -> str:
        return ",".join("?" for _ in ids)

    def add(self, payload: Dict[str, Any]) -> None:
        text = json.dumps(payload, separators=(",", ":"))
        with self._lock, self._conn:
            self._conn.execute(
                "INSERT INTO outbox (created_at, payload) VALUES (?, ?)", (_now_utc(), text)
            )
        self._adds += 1
        if self._adds % 100 == 0:
            self.trim()

    def trim(self) -> None:
        excess = 0
        with self._lock, self._conn:
            total = self._conn.execute("SELECT COUNT(*) FROM outbox").fetchone()[0]
            excess = total - self.max_rows
            if excess > 0:
                self._conn.execute(
                    "DELETE FROM outbox WHERE id IN (SELECT id FROM outbox ORDER BY id LIMIT ?)",
                    (excess,),
                )
        if excess > 0:
            LOG.warning("Antrean lokal penuh (%d), %d data terlama dibuang (masih ada di CSV)",
                        self.max_rows, excess)

    def fetch(self, limit: int) -> List[Tuple[int, Dict[str, Any]]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT id, payload FROM outbox ORDER BY id LIMIT ?", (limit,)
            ).fetchall()
        items, broken = [], []
        for row_id, text in rows:
            try:
                items.append((row_id, json.loads(text)))
            except json.JSONDecodeError:
                broken.append(row_id)
        if broken:
            self.reject(broken, "payload JSON rusak")
        return items

    def delete(self, ids: List[int]) -> None:
        if not ids:
            return
        with self._lock, self._conn:
            self._conn.execute(f"DELETE FROM outbox WHERE id IN ({self._marks(ids)})", ids)

    def mark_failed(self, ids: List[int], message: str) -> None:
        if not ids:
            return
        with self._lock, self._conn:
            self._conn.execute(
                f"UPDATE outbox SET attempts = attempts + 1, last_error = ? "
                f"WHERE id IN ({self._marks(ids)})",
                [message[:300], *ids],
            )

    def reject(self, ids: List[int], message: str) -> None:
        if not ids:
            return
        with self._lock, self._conn:
            self._conn.execute(
                f"INSERT OR REPLACE INTO rejected (id, created_at, rejected_at, payload, error) "
                f"SELECT id, created_at, ?, payload, ? FROM outbox WHERE id IN ({self._marks(ids)})",
                [_now_utc(), message[:300], *ids],
            )
            self._conn.execute(f"DELETE FROM outbox WHERE id IN ({self._marks(ids)})", ids)

    def count(self) -> int:
        with self._lock:
            return self._conn.execute("SELECT COUNT(*) FROM outbox").fetchone()[0]

    def migrate_jsonl(self, legacy_path: Path) -> int:
        """Pindahkan antrean JSONL versi lama ke outbox SQLite (sekali saja)."""
        legacy_path = Path(legacy_path)
        if not legacy_path.is_file():
            return 0
        moved = 0
        try:
            with legacy_path.open("r", encoding="utf-8") as handle, self._lock, self._conn:
                for line in handle:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    self._conn.execute(
                        "INSERT INTO outbox (created_at, payload) VALUES (?, ?)", (_now_utc(), line)
                    )
                    moved += 1
            legacy_path.rename(legacy_path.with_name(legacy_path.name + ".migrated"))
            LOG.info("%d data dari antrean lama %s dipindahkan ke outbox", moved, legacy_path.name)
        except (OSError, sqlite3.Error) as exc:
            LOG.warning("Gagal memindahkan antrean lama: %s", exc)
        return moved

    def close(self) -> None:
        with self._lock:
            try:
                self._conn.close()
            except sqlite3.Error:
                pass


# ============================================================
# API UPLOADER (THREAD LATAR BELAKANG)
# ============================================================
class IngestError(RuntimeError):
    RETRY = "retry"          # jaringan/server sementara bermasalah -> coba lagi
    AUTH = "auth"            # API key ditolak -> jeda, data disimpan
    CONFIG = "config"        # URL salah / redirect -> jeda, data disimpan
    TOO_LARGE = "too_large"  # batch terlalu besar -> perkecil batch
    INVALID = "invalid"      # data ditolak server -> pindah ke tabel rejected

    def __init__(self, message: str, kind: str = RETRY) -> None:
        super().__init__(message)
        self.kind = kind


class _NoRedirect(request.HTTPRedirectHandler):
    """Jangan ikuti redirect: urllib mengubah POST jadi GET saat redirect,
    sehingga server bisa membalas 200 padahal data tidak pernah diterima."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class Uploader(threading.Thread):
    MAX_BACKOFF = 60.0
    PAUSE_SECONDS = 60.0

    def __init__(self, url: str, api_key: str, outbox: Outbox, timeout: float = 10.0,
                 verify: bool = True, batch_size: int = 100) -> None:
        super().__init__(name="enviro-uploader", daemon=True)
        self.url = url
        self.api_key = api_key
        self.outbox = outbox
        self.timeout = timeout
        self.batch_size = max(1, min(int(batch_size), 500))
        context = ssl.create_default_context() if verify else ssl._create_unverified_context()
        self._opener = request.build_opener(_NoRedirect(), request.HTTPSHandler(context=context))
        self.backoff = 0.0
        self.retry_at = 0.0
        self.last_error: Optional[str] = None
        self.last_success: Optional[str] = None
        self._stop_event = threading.Event()
        self._wake = threading.Event()

    def notify(self) -> None:
        """Dipanggil loop utama setiap ada data baru di outbox."""
        self._wake.set()

    def stop(self) -> None:
        self._stop_event.set()
        self._wake.set()
        if self.is_alive():
            self.join(timeout=self.timeout + 2)

    def status_text(self) -> str:
        now = time.monotonic()
        if self.last_error and now < self.retry_at:
            return f"GAGAL ({self.last_error[:50]}), coba lagi {self.retry_at - now:.0f} dtk"
        if self.last_success:
            return f"OK, terakhir terkirim {self.last_success}"
        return "menunggu"

    # ---------------- loop thread ----------------
    def run(self) -> None:
        while not self._stop_event.is_set():
            if time.monotonic() >= self.retry_at:
                try:
                    self.flush()
                except Exception as exc:  # thread tidak boleh mati
                    self._on_failure(IngestError(f"error tak terduga: {exc}"))
            self._wake.wait(timeout=1.0)
            self._wake.clear()

    def flush(self) -> None:
        """Kirim isi outbox per batch sampai kosong atau terjadi kegagalan."""
        sent_total = 0
        recovering = self.last_error is not None

        while not self._stop_event.is_set():
            items = self.outbox.fetch(self.batch_size)
            if not items:
                break
            ids = [row_id for row_id, _ in items]

            try:
                self._send([payload for _, payload in items])
            except IngestError as exc:
                if exc.kind == IngestError.TOO_LARGE and len(items) > 1:
                    self.batch_size = max(1, len(items) // 2)
                    LOG.warning("Batch terlalu besar, diperkecil ke %d", self.batch_size)
                    continue
                if exc.kind in (IngestError.INVALID, IngestError.TOO_LARGE):
                    if len(items) == 1:
                        self._reject(ids, exc)
                        continue
                    sent, ok = self._send_one_by_one(items)  # cari data yang ditolak
                    sent_total += sent
                    if ok:
                        continue
                    break
                self.outbox.mark_failed(ids, str(exc))
                self._on_failure(exc)
                break

            self.outbox.delete(ids)
            sent_total += len(ids)
            self._on_success()

        if sent_total and (recovering or sent_total > 1):
            LOG.info("Terkirim %d data (sisa antrean lokal %d)", sent_total, self.outbox.count())

    def _send_one_by_one(self, items: List[Tuple[int, Dict[str, Any]]]) -> Tuple[int, bool]:
        sent = 0
        for row_id, payload in items:
            try:
                self._send([payload])
            except IngestError as exc:
                if exc.kind in (IngestError.INVALID, IngestError.TOO_LARGE):
                    self._reject([row_id], exc)
                    continue
                self.outbox.mark_failed([row_id], str(exc))
                self._on_failure(exc)
                return sent, False
            self.outbox.delete([row_id])
            sent += 1
            self._on_success()
        return sent, True

    def _reject(self, ids: List[int], exc: Exception) -> None:
        self.outbox.reject(ids, str(exc))
        LOG.warning("%d data ditolak server, disimpan di tabel 'rejected': %s", len(ids), exc)

    def _on_success(self) -> None:
        if self.last_error is not None:
            LOG.info("Koneksi ke server pulih")
        self.backoff = 0.0
        self.retry_at = 0.0
        self.last_error = None
        self.last_success = datetime.now().strftime("%H:%M:%S")

    def _on_failure(self, exc: IngestError) -> None:
        self.last_error = str(exc)
        if exc.kind == IngestError.AUTH:
            delay = self.PAUSE_SECONDS
            LOG.error("API key ditolak: %s -> periksa ENVIRO_API_KEY. Data tetap disimpan lokal.", exc)
        elif exc.kind == IngestError.CONFIG:
            delay = self.PAUSE_SECONDS
            LOG.error("Endpoint bermasalah: %s -> periksa ENVIRO_URL (%s). Data tetap disimpan lokal.",
                      exc, self.url)
        else:
            self.backoff = min(self.MAX_BACKOFF, max(5.0, self.backoff * 2 or 5.0))
            delay = self.backoff
            LOG.warning("Gagal kirim: %s", exc)
        self.retry_at = time.monotonic() + delay
        LOG.warning("%d data menunggu di antrean lokal, coba lagi %.0f detik",
                    self.outbox.count(), delay)

    # ---------------- HTTP ----------------
    def _send(self, payloads: List[Dict[str, Any]]) -> None:
        body = json.dumps({"readings": payloads}, separators=(",", ":")).encode("utf-8")
        req = request.Request(
            self.url, data=body, method="POST",
            headers={
                "Content-Type": "application/json",
                "x-api-key": self.api_key,
                "User-Agent": "enviro-raspi-node/1.3",
            },
        )
        try:
            with self._opener.open(req, timeout=self.timeout) as resp:
                if not 200 <= resp.status < 300:
                    raise IngestError(f"HTTP {resp.status}")
                resp.read()
        except error.HTTPError as exc:
            try:
                detail = exc.read().decode("utf-8", "replace")[:300]
            except Exception:
                detail = ""
            code = exc.code
            message = f"HTTP {code}: {detail}".strip()
            if code in (401, 403):
                kind = IngestError.AUTH
            elif 300 <= code < 400:
                kind = IngestError.CONFIG
                message = f"HTTP {code} redirect ke {exc.headers.get('Location')}"
            elif code in (404, 405):
                kind = IngestError.CONFIG
            elif code == 413:
                kind = IngestError.TOO_LARGE
            elif code in (408, 425, 429):
                kind = IngestError.RETRY
            elif 400 <= code < 500:
                kind = IngestError.INVALID
            else:
                kind = IngestError.RETRY
            raise IngestError(message, kind) from exc
        except error.URLError as exc:
            raise IngestError(f"tidak bisa terhubung: {exc.reason}") from exc
        except (TimeoutError, socket.timeout) as exc:
            raise IngestError("permintaan timeout") from exc
        except (OSError, http.client.HTTPException) as exc:
            raise IngestError(f"koneksi terputus: {exc}") from exc


# ============================================================
# HARDWARE INITIALIZATION
# ============================================================
class FanCycler(threading.Thread):
    """Thread kipas: ON selama FAN_ON_SECONDS, OFF sebentar FAN_OFF_SECONDS, ulangi.

    Berjalan terpisah dari loop sensor, jadi jeda OFF tetap tepat 0,5 detik
    walaupun pembacaan sensor sedang lama. Tidak menulis log tiap siklus
    supaya journal (dan HMI) tidak penuh.
    """

    def __init__(self, device, duty_percent: int) -> None:
        super().__init__(name="fan-cycler", daemon=True)
        self.device = device
        self.on_value = duty_percent / 100.0
        self.cycles = 0
        self._stop_event = threading.Event()

    def run(self) -> None:
        # wait() mengembalikan True jika stop diminta -> keluar dari loop
        while not self._stop_event.wait(FAN_ON_SECONDS):
            try:
                self.device.value = 0.0                      # OFF sebentar
                if self._stop_event.wait(FAN_OFF_SECONDS):
                    break
                self.device.value = self.on_value            # ON lagi
                self.cycles += 1
            except Exception as e:
                LOG.warning("Kipas: gagal menjalankan siklus: %s", e)

    def stop(self) -> None:
        self._stop_event.set()
        if self.is_alive():
            self.join(timeout=2)


def initialize_pwm():
    """Nyalakan kipas, lalu jalankan siklus ON 10 dtk / OFF 0,5 dtk di thread terpisah."""
    global pwm, fan_cycler
    LOG.info("Inisialisasi PWM pada GPIO %d (%d Hz)", PWM_PIN, PWM_FREQ)
    try:
        pwm = PWMOutputDevice(PWM_PIN, frequency=PWM_FREQ)
        pwm.value = PWM_ON_DUTY / 100.0
        LOG.info("PWM GPIO %d: ON (%d%%)", PWM_PIN, PWM_ON_DUTY)
        fan_cycler = FanCycler(pwm, PWM_ON_DUTY)
        fan_cycler.start()
        LOG.info("Siklus kipas: ON %.1f dtk, OFF %.1f dtk, berulang",
                 FAN_ON_SECONDS, FAN_OFF_SECONDS)
    except Exception as e:
        LOG.error("Gagal inisialisasi PWM: %s", e)
        pwm = None


def initialize_i2c():
    global smbus, i2c
    LOG.info("I2C BUS %s (%s)", I2C_BUS_NUMBER, I2C_DEVICE)
    try:
        smbus = smbus2.SMBus(I2C_BUS_NUMBER)
    except Exception as e:
        LOG.error("SMBus Init: %s", e)
        return False
    try:
        i2c = I2C(I2C_BUS_NUMBER)
    except Exception as e:
        LOG.error("Blinka ExtendedI2C Init: %s", e)
        return False
    return True


def initialize_sensors():
    global sps30, sps30_transceiver, mics_ready, mics_r0_ox, mics_r0_red, ads, mq136, mg811, sht41, bmp280

    # SPS30
    try:
        sps30_transceiver = LinuxI2cTransceiver(I2C_DEVICE)
        sps30 = Sps30Device(I2cChannel(I2cConnection(sps30_transceiver), slave_address=SPS30_ADDRESS, crc=CrcCalculator(8, 0x31, 0xFF, 0x00)))
        try:
            sps30.stop_measurement()
            time.sleep(0.1)
        except Exception:
            pass
        sps30.start_measurement(OutputFormat.OUTPUT_FORMAT_FLOAT)
        time.sleep(0.1)
        LOG.info("SPS30 initialized")
    except Exception as e:
        LOG.error("SPS30 Init Error: %s", e)

    # ADS1115 (MQ136 & MG811)
    try:
        ads = ADS.ADS1115(i2c, address=ADS_ADDRESS)
        ads.gain = ADS_GAIN
        mq136 = AnalogIn(ads, ads1x15.Pin.A0)
        mg811 = AnalogIn(ads, ads1x15.Pin.A2)
        LOG.info("ADS1115 initialized -> MQ-136 di A0, MG-811 di A2")
    except Exception as e:
        LOG.error("ADS1115 Init Error: %s", e)

    # SHT41
    try:
        sht41 = adafruit_sht4x.SHT4x(i2c, address=SHT41_ADDRESS)
        _ = sht41.serial_number
        LOG.info("SHT41 initialized")
    except Exception as e:
        LOG.error("SHT41 Init Error: %s", e)

    # BMP280
    try:
        bmp280 = adafruit_bmp280.Adafruit_BMP280_I2C(i2c, address=BMP280_ADDRESS)
        bmp280.sea_level_pressure = 1013.25
        LOG.info("BMP280 initialized")
    except Exception as e:
        LOG.error("BMP280 Init Error: %s", e)

    # MiCS-4514
    if smbus:
        try:
            mode = smbus.read_byte_data(MICS_ADDRESS, 0x0A)
            if mode == 0x00:
                smbus.write_byte_data(MICS_ADDRESS, 0x0A, 0x01)
                time.sleep(0.5)

            LOG.info("MiCS-4514 Warmup (%ds)...", MICS_WARMUP_SECONDS)
            time.sleep(MICS_WARMUP_SECONDS)

            ox_samples, red_samples = [], []
            for i in range(MICS_CALIBRATION_SAMPLES):
                data = smbus.read_i2c_block_data(MICS_ADDRESS, 0x04, 6)
                power = (data[4] << 8) | data[5]
                ox = max(0, power - ((data[0] << 8) | data[1]))
                red = max(0, power - ((data[2] << 8) | data[3]))
                ox_samples.append(ox)
                red_samples.append(red)
                time.sleep(1)

            mics_r0_ox = sum(ox_samples) / len(ox_samples)
            mics_r0_red = sum(red_samples) / len(red_samples)
            if mics_r0_ox <= 0 or mics_r0_red <= 0:
                raise ValueError("Invalid MiCS R0 calibration")
            mics_ready = True
            LOG.info("MiCS-4514 initialized (R0 OX:%.2f, RED:%.2f)", mics_r0_ox, mics_r0_red)
        except Exception as e:
            LOG.error("MiCS-4514 Init Error: %s", e)


# ============================================================
# SENSOR READING LOGIC
# ============================================================
SPS30_READY_TIMEOUT = 1.5     # detik menunggu data baru (SPS30 update tiap 1 dtk)
SPS30_RESTART_AFTER = 5       # restart pengukuran setelah N kali gagal beruntun
sps30_fail_count = 0
sps30_stats = {"ok": 0, "not_ready": 0, "error": 0, "restart": 0}


def _sps30_restart() -> None:
    """Hentikan lalu mulai ulang pengukuran SPS30 (pemulihan otomatis)."""
    sps30_stats["restart"] += 1
    LOG.warning("SPS30: %d kali gagal beruntun -> restart pengukuran", SPS30_RESTART_AFTER)
    try:
        sps30.stop_measurement()
    except Exception:
        pass
    time.sleep(0.2)
    try:
        sps30.start_measurement(OutputFormat.OUTPUT_FORMAT_FLOAT)
    except Exception as e:
        LOG.error("SPS30: gagal restart: %s", e)


def read_sps30() -> Dict[str, Any]:
    global sps30_fail_count
    reason = None
    try:
        # Data baru muncul tiap ~1 detik. Kalau belum siap, tunggu sebentar
        # daripada langsung menyerah (ini penyebab utama nilai None).
        deadline = time.monotonic() + SPS30_READY_TIMEOUT
        ready = bool(sps30.read_data_ready_flag())
        while not ready and time.monotonic() < deadline:
            time.sleep(0.1)
            ready = bool(sps30.read_data_ready_flag())

        if ready:
            v = sps30.read_measurement_values_float()
            sps30_fail_count = 0
            sps30_stats["ok"] += 1
            return {"pm1_0": v[0], "pm2_5": v[1], "pm4_0": v[2], "pm10_0": v[3], "nc0_5": v[4],
                    "nc1_0": v[5], "nc2_5": v[6], "nc4_0": v[7], "nc10_0": v[8],
                    "typical_particle_size": v[9]}
        reason = f"data belum siap setelah {SPS30_READY_TIMEOUT:.1f} dtk"
        sps30_stats["not_ready"] += 1
    except Exception as e:
        # Biasanya error I2C: CRC salah / NACK / Remote I/O error
        reason = f"error I2C: {type(e).__name__}: {e}"
        sps30_stats["error"] += 1

    sps30_fail_count += 1
    LOG.warning("SPS30 gagal dibaca (%s) | total ok=%d belum-siap=%d error=%d restart=%d",
                reason, sps30_stats["ok"], sps30_stats["not_ready"],
                sps30_stats["error"], sps30_stats["restart"])
    if sps30_fail_count >= SPS30_RESTART_AFTER:
        sps30_fail_count = 0
        _sps30_restart()
    return {}


def read_sensors() -> Dict[str, Any]:
    data = {k: None for k in CSV_HEADER}

    # SPS30
    if sps30:
        data.update(read_sps30())

    # MiCS-4514
    if mics_ready and smbus:
        try:
            d = smbus.read_i2c_block_data(MICS_ADDRESS, 0x04, 6)
            p = (d[4] << 8) | d[5]
            ox, red = max(0, p - ((d[0] << 8) | d[1])), max(0, p - ((d[2] << 8) | d[3]))
            r_ox, r_red = ox / mics_r0_ox, red / mics_r0_red

            co = max(0, (0.425 - r_red) / 0.000405) if r_red <= 0.425 else 0
            ch4 = max(0, (0.786 - r_red) / 0.000023) if r_red <= 0.786 else 0
            eth = max(0, (0.306 - r_red) / 0.00057) if r_red <= 0.306 else 0
            h2 = max(0, (0.279 - r_red) / 0.00026) if r_red <= 0.279 else 0
            nh3 = max(0, (0.8 - r_red) / 0.0015) if r_red <= 0.8 else 0
            no2 = max(0, (r_ox - 0.045) / 6.13) if r_ox >= 1.1 else 0

            data.update({"mics_ox_adc": ox, "mics_red_adc": red, "mics_power": p, "mics_ratio_ox": r_ox, "mics_ratio_red": r_red,
                         "co_ppm": min(co, 1000), "ch4_ppm": min(ch4, 25000), "ethanol_ppm": min(eth, 500),
                         "h2_ppm": min(h2, 1000), "nh3_ppm": min(nh3, 500), "no2_ppm": min(no2, 10)})
        except Exception:
            pass

    # MQ136 (SO2)
    if mq136:
        try:
            raw_val = mq136.value
            volt = mq136.voltage
            so2_ppm = 0.0

            # Mencegah division by zero jika volt sangat kecil
            if volt > 0.01:
                # Menghitung Rs (Sensor Resistance)
                rs = MQ136_RL * (MQ136_VC - volt) / volt
                # Rasio Rs/R0
                ratio = rs / MQ136_R0
                # Formula PPM dari kurva datasheet
                if ratio > 0:
                    so2_ppm = MQ136_A * math.pow(ratio, MQ136_B)

            data.update({"mq136_raw": raw_val, "mq136_voltage": volt, "so2_ppm": so2_ppm})
        except Exception:
            pass

    # MG811 (CO2)
    if mg811:
        try:
            raw_val = mg811.value
            volt = mg811.voltage
            # Semakin gas naik, voltage semakin turun.
            calc_v = min(volt, MG811_V400)
            co2_ppm = 400.0 * math.pow(10, (MG811_V400 - calc_v) / MG811_DELTA)
            data.update({"mg811_raw": raw_val, "mg811_voltage": volt, "co2_ppm": co2_ppm})
        except Exception:
            pass

    # SHT41
    if sht41:
        try:
            t, h = sht41.measurements
            data.update({"sht41_temperature": t, "sht41_humidity": h})
        except Exception:
            pass

    # BMP280
    if bmp280:
        try:
            data.update({"bmp280_temperature": bmp280.temperature, "bmp280_pressure": bmp280.pressure, "bmp280_altitude": bmp280.altitude})
        except Exception:
            pass

    return data


def build_reading(raw: Dict[str, Any], moment: datetime) -> Reading:
    return Reading(
        gases={
            "co": raw.get("co_ppm"), "ch4": raw.get("ch4_ppm"),
            "c2h5oh": raw.get("ethanol_ppm"), "h2": raw.get("h2_ppm"),
            "nh3": raw.get("nh3_ppm"), "no2": raw.get("no2_ppm"),
            "co2": raw.get("co2_ppm"),
            "so2": raw.get("so2_ppm"),  # SO2 dalam PPM ke Dashboard
        },
        sps30={
            "pm1": raw.get("pm1_0"), "pm25": raw.get("pm2_5"),
            "pm4": raw.get("pm4_0"), "pm10": raw.get("pm10_0"),
        },
        extra={
            "so2_raw": raw.get("mq136_raw"),
            "so2_voltage": raw.get("mq136_voltage"),  # kompatibilitas web lama
            "mg811_raw": raw.get("mg811_raw"),
            "mg811_voltage": raw.get("mg811_voltage"),
            "temp_sht": raw.get("sht41_temperature"),
            "humidity": raw.get("sht41_humidity"),
            "temp_bmp": raw.get("bmp280_temperature"),
            "pressure": raw.get("bmp280_pressure"),
            "altitude": raw.get("bmp280_altitude"),
        },
        timestamp=moment,
    )


def fmt(value: Any, digits: int = 1) -> str:
    return f"{value:.{digits}f}" if isinstance(value, (int, float)) else "None"


# ============================================================
# MAIN LOOP & SHUTDOWN
# ============================================================
def cleanup():
    LOG.info("Cleaning up hardware...")
    if fan_cycler:
        fan_cycler.stop()  # hentikan siklus dulu supaya kipas tidak dinyalakan lagi
    if pwm:
        try:
            pwm.off()
        except Exception:
            pass
    if sps30:
        try:
            sps30.stop_measurement()
        except Exception:
            pass
    if sps30_transceiver:
        try:
            sps30_transceiver.close()
        except Exception:
            pass
    if smbus:
        try:
            smbus.close()
        except Exception:
            pass


def env_flag(name: str, default: str = "1") -> bool:
    return os.getenv(name, default).strip().lower() not in ("0", "false", "no", "off")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Raspberry Pi Enviro Monitor Node")
    parser.add_argument("--url", default=ENVIRO_URL)
    parser.add_argument("--api-key", default=os.getenv("ENVIRO_API_KEY", ""))
    parser.add_argument("--device-id", default=os.getenv("ENVIRO_DEVICE_ID", "node-01"))
    parser.add_argument("--interval", type=float, default=float(os.getenv("ENVIRO_INTERVAL", "5")))
    parser.add_argument("--outbox", default=os.getenv("ENVIRO_OUTBOX", "enviro_outbox.db"),
                        help="file antrean lokal SQLite")
    parser.add_argument("--outbox-max", type=int, default=int(os.getenv("ENVIRO_OUTBOX_MAX", "200000")),
                        help="maksimum data tertunda (default 200000 ~ 11 hari pada interval 5 dtk)")
    parser.add_argument("--batch-size", type=int, default=int(os.getenv("ENVIRO_BATCH_SIZE", "100")))
    parser.add_argument("--queue", default=os.getenv("ENVIRO_QUEUE", "enviro_queue.jsonl"),
                        help="antrean JSONL versi lama (otomatis dipindah ke outbox)")
    parser.add_argument("--timeout", type=float, default=float(os.getenv("ENVIRO_TIMEOUT", "10")))
    parser.add_argument("--insecure", action="store_true", default=not env_flag("ENVIRO_VERIFY_SSL"),
                        help="matikan verifikasi SSL (hanya untuk tes)")
    parser.add_argument("--print", dest="print_only", action="store_true", help="Hanya print, jangan upload API")
    args = parser.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")

    # --- Sinyal stop (CTRL+C / systemctl stop) ---
    stopping = threading.Event()

    def handle_signal(signum, frame):
        LOG.info("Menerima sinyal stop, menyelesaikan proses...")
        stopping.set()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    outbox: Optional[Outbox] = None
    uploader: Optional[Uploader] = None

    try:
        initialize_pwm()
        if not initialize_i2c():
            return 1

        initialize_sensors()

        # Setup CSV
        if not (os.path.isfile(LOG_FILE) and os.path.getsize(LOG_FILE) > 0):
            with open(LOG_FILE, "w", newline="") as f:
                csv.DictWriter(f, fieldnames=CSV_HEADER).writeheader()

        # Setup antrean lokal + uploader
        if not args.print_only:
            try:
                outbox = Outbox(local_path(args.outbox), args.outbox_max)
                outbox.migrate_jsonl(local_path(args.queue))
            except (OSError, sqlite3.Error) as exc:
                LOG.error("Outbox lokal tidak bisa dibuka: %s -> data hanya ke CSV", exc)
                outbox = None

            if OLD_SERVER_HOST in args.url:
                LOG.warning("ENVIRO_URL masih memakai server lama (%s). "
                            "Hapus/ubah baris ENVIRO_URL di node.env!", args.url)

            if outbox is not None and args.api_key:
                uploader = Uploader(args.url, args.api_key, outbox, timeout=args.timeout,
                                    verify=not args.insecure, batch_size=args.batch_size)
                uploader.start()
                LOG.info("Upload ke %s | antrean lokal: %d data tertunda", args.url, outbox.count())
            elif outbox is not None:
                LOG.warning("ENVIRO_API_KEY kosong! Data disimpan di CSV dan antrean lokal, "
                            "dikirim otomatis setelah API key diisi.")

        LOG.info("Sistem Monitoring Berjalan. Device: %s | Interval Sensor: %ss",
                 args.device_id, args.interval)

        # Status kipas: ON terus selama PWM berhasil diinisialisasi
        pwm_active = pwm is not None
        last_sensor_read = 0.0

        while not stopping.is_set():
            now = time.monotonic()

            # --- PEMBACAAN SENSOR ---
            if now - last_sensor_read >= args.interval:
                last_sensor_read = now

                moment = datetime.now(timezone.utc)
                raw = read_sensors()
                raw["timestamp"] = moment.astimezone().replace(tzinfo=None).isoformat(timespec="seconds")

                print("\n" + "=" * 65)
                print("          ENVIRONMENT MONITORING SYSTEM")
                print("=" * 65)
                print(f"Timestamp: {raw['timestamp']}")
                print(f"SPS30  -> PM2.5: {fmt(raw['pm2_5'], 2)} | PM10: {fmt(raw['pm10_0'], 2)} ug/m3")
                print(f"MiCS   -> CO: {fmt(raw['co_ppm'])} ppm | NO2: {fmt(raw['no2_ppm'], 2)} ppm")
                print(f"MQ-136 -> SO2: {fmt(raw['so2_ppm'])} ppm | Volt: {fmt(raw['mq136_voltage'], 3)} V")
                print(f"MG-811 -> CO2: {fmt(raw['co2_ppm'])} ppm | Volt: {fmt(raw['mg811_voltage'], 3)} V")
                print(f"SHT41  -> {fmt(raw['sht41_temperature'], 2)} C | {fmt(raw['sht41_humidity'], 1)} %")
                print(f"BMP280 -> {fmt(raw['bmp280_pressure'], 2)} hPa | {fmt(raw['bmp280_temperature'], 2)} C")
                print(f"PWM    -> {'ON (%d%%)' % PWM_ON_DUTY if pwm_active else 'OFF (0%)'}"
                      f" | siklus OFF {FAN_OFF_SECONDS:g} dtk tiap {FAN_ON_SECONDS:g} dtk")
                if outbox is not None:
                    status = uploader.status_text() if uploader else "nonaktif (API key kosong)"
                    print(f"API    -> {status} | antrean lokal: {outbox.count()} data")
                print("=" * 65)

                # 1. Simpan ke CSV lokal (selalu)
                try:
                    with open(LOG_FILE, "a", newline="") as f:
                        csv.DictWriter(f, fieldnames=CSV_HEADER).writerow(raw)
                except Exception as e:
                    LOG.error("Gagal tulis CSV: %s", e)

                # 2. Simpan ke antrean lokal, thread uploader yang mengirim
                reading = build_reading(raw, moment)
                if outbox is not None and not reading.is_empty():
                    try:
                        outbox.add(reading.to_payload(args.device_id))
                        if uploader:
                            uploader.notify()
                    except sqlite3.Error as exc:
                        LOG.error("Gagal simpan ke antrean lokal: %s (data tetap di CSV)", exc)

            # Loop delay singkat agar tidak memonopoli CPU
            stopping.wait(0.1)

    except Exception as e:
        LOG.error("Unexpected error in main loop: %s", e)
    finally:
        cleanup()  # matikan kipas & sensor dulu
        if uploader:
            uploader.stop()
        if outbox is not None:
            try:
                LOG.info("%d data tersimpan di antrean lokal, dikirim saat program jalan lagi",
                         outbox.count())
            except sqlite3.Error:
                pass
            if uploader is None or not uploader.is_alive():
                outbox.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
