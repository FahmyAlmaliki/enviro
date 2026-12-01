#!/usr/bin/env python3
"""Raspberry Pi Environment Monitoring + Robust Enviro Monitor Ingest + PWM Control.

Membaca sensor (SPS30, MiCS-4514, MQ-136, MG-811, SHT41, BMP280) via I2C Bus 3,
mengkalibrasi MQ-136 (SO2) dan MG-811 (CO2) dari Voltage ke PPM, 
menyimpannya ke CSV, menaruhnya di antrean offline-first untuk dikirim ke API,
serta mengontrol PWM pada GPIO 5 secara non-blocking.
"""

from __future__ import annotations

import argparse
import csv
import json
import logging
import math
import os
import signal
import ssl
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional
from urllib import error, request

try:
    from zoneinfo import ZoneInfo
except ImportError:  # pragma: no cover
    ZoneInfo = None

# ============================================================
# HARDWARE LIBRARIES
# ============================================================
import smbus2
from smbus2 import i2c_msg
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
I2C_BUS_NUMBER = 3
I2C_DEVICE = f"/dev/i2c-{I2C_BUS_NUMBER}"

SPS30_ADDRESS = 0x69
MICS_ADDRESS = 0x75
ADS_ADDRESS = 0x48
SHT41_ADDRESS = 0x44
BMP280_ADDRESS = 0x76

LOG_FILE = "environment_monitoring.csv"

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
MQ136_A  = 40.44    # Konstanta pengali datasheet untuk SO2
MQ136_B  = -1.086   # Eksponen pembagi datasheet untuk SO2

# --- PWM GPIO ---
PWM_PIN = 5
PWM_FREQ = 1000
PWM_CYCLE_TIME = 10.0 # 10 detik nyala, 10 detik mati

LOG = logging.getLogger("enviro-pi")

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
# UTILITIES & DATACLASS
# ============================================================
def load_env_file(filepath="node.env"):
    env_path = Path(__file__).resolve().parent / filepath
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

@dataclass
class Reading:
    gases: Dict[str, float] = field(default_factory=dict)
    sps30: Dict[str, float] = field(default_factory=dict)
    extra: Dict[str, float] = field(default_factory=dict)
    timestamp: datetime = field(default_factory=lambda: datetime.now(timezone.utc))

    def is_empty(self) -> bool:
        return not self.gases and not self.sps30 and not self.extra

    def to_payload(self, device_id: str) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "device_id": device_id,
            "timestamp": self.timestamp.astimezone(timezone.utc)
            .isoformat(timespec="milliseconds")
            .replace("+00:00", "Z"),
            "gases": {key: round(value, 2) for key, value in self.gases.items() if value is not None},
            "sps30": {key: round(value, 2) for key, value in self.sps30.items() if value is not None},
        }
        for key, value in self.extra.items():
            if value is not None:
                payload[key] = round(value, 2)
        return payload

# ============================================================
# API INGEST CLIENT & QUEUE
# ============================================================
class IngestError(RuntimeError):
    def __init__(self, message: str, fatal: bool = False) -> None:
        super().__init__(message)
        self.fatal = fatal

class IngestClient:
    def __init__(self, url: str, api_key: str, timeout: float = 10.0, verify: bool = True) -> None:
        self.url = url
        self.api_key = api_key
        self.timeout = timeout
        self.context = None if verify else ssl._create_unverified_context()

    def send(self, payloads: List[Dict[str, Any]]) -> None:
        if not self.api_key:
            return
        body = json.dumps({"readings": payloads}, separators=(",", ":")).encode("utf-8")
        req = request.Request(
            self.url, data=body, method="POST",
            headers={
                "Content-Type": "application/json",
                "x-api-key": self.api_key,
                "User-Agent": "enviro-raspi-node/1.2",
            },
        )
        try:
            with request.urlopen(req, timeout=self.timeout, context=self.context) as resp:
                if not 200 <= resp.status < 300:
                    raise IngestError(f"HTTP {resp.status}")
        except error.HTTPError as exc:
            detail = exc.read().decode("utf-8", "replace")[:300]
            raise IngestError(f"HTTP {exc.code}: {detail}", fatal=exc.code in (401, 403)) from exc
        except error.URLError as exc:
            raise IngestError(f"tidak bisa terhubung: {exc.reason}") from exc
        except TimeoutError as exc:
            raise IngestError("permintaan timeout") from exc

class PendingQueue:
    def __init__(self, path: str, max_items: int = 5000) -> None:
        self.path = Path(path)
        self.max_items = max_items
        self.items: List[Dict[str, Any]] = []
        self._load()

    def _load(self) -> None:
        if not self.path.exists(): return
        try:
            with self.path.open("r", encoding="utf-8") as handle:
                for line in handle:
                    if line.strip(): self.items.append(json.loads(line.strip()))
        except Exception as exc:
            LOG.warning("Gagal membaca antrean %s: %s", self.path, exc)

    def _save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temp = self.path.with_suffix(".tmp")
            with temp.open("w", encoding="utf-8") as handle:
                for item in self.items:
                    handle.write(json.dumps(item, separators=(",", ":")) + "\n")
            os.replace(temp, self.path)
        except OSError as exc:
            LOG.warning("Gagal menyimpan antrean: %s", exc)

    def add(self, payload: Dict[str, Any]) -> None:
        self.items.append(payload)
        if len(self.items) > self.max_items:
            dropped = len(self.items) - self.max_items
            self.items = self.items[dropped:]
            LOG.warning("Antrean penuh, %d data terlama dibuang", dropped)
        self._save()

    def flush(self, client: IngestClient, batch_size: int = 200) -> int:
        sent = 0
        while self.items:
            batch = self.items[:batch_size]
            client.send(batch)
            del self.items[: len(batch)]
            sent += len(batch)
            self._save()
        return sent

    def __len__(self) -> int:
        return len(self.items)

# ============================================================
# HARDWARE INITIALIZATION
# ============================================================
def initialize_pwm():
    global pwm
    LOG.info("Inisialisasi PWM pada GPIO %d (%d Hz)", PWM_PIN, PWM_FREQ)
    try:
        pwm = PWMOutputDevice(PWM_PIN, frequency=PWM_FREQ)
    except Exception as e:
        LOG.error("Gagal inisialisasi PWM: %s", e)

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
        try: sps30.stop_measurement(); time.sleep(0.1)
        except: pass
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
            if mics_r0_ox <= 0 or mics_r0_red <= 0: raise ValueError("Invalid MiCS R0 calibration")
            mics_ready = True
            LOG.info("MiCS-4514 initialized (R0 OX:%.2f, RED:%.2f)", mics_r0_ox, mics_r0_red)
        except Exception as e:
            LOG.error("MiCS-4514 Init Error: %s", e)

# ============================================================
# SENSOR READING LOGIC
# ============================================================
def read_sensors() -> Dict[str, Any]:
    data = {k: None for k in CSV_HEADER}
    
    # SPS30
    if sps30:
        try:
            if sps30.read_data_ready_flag():
                v = sps30.read_measurement_values_float()
                data.update({"pm1_0":v[0],"pm2_5":v[1],"pm4_0":v[2],"pm10_0":v[3],"nc0_5":v[4],"nc1_0":v[5],"nc2_5":v[6],"nc4_0":v[7],"nc10_0":v[8],"typical_particle_size":v[9]})
        except Exception: pass

    # MiCS-4514
    if mics_ready and smbus:
        try:
            d = smbus.read_i2c_block_data(MICS_ADDRESS, 0x04, 6)
            p = (d[4] << 8) | d[5]
            ox, red = max(0, p - ((d[0] << 8) | d[1])), max(0, p - ((d[2] << 8) | d[3]))
            r_ox, r_red = ox / mics_r0_ox, red / mics_r0_red
            
            co = max(0, (0.425 - r_red)/0.000405) if r_red <= 0.425 else 0
            ch4 = max(0, (0.786 - r_red)/0.000023) if r_red <= 0.786 else 0
            eth = max(0, (0.306 - r_red)/0.00057) if r_red <= 0.306 else 0
            h2 = max(0, (0.279 - r_red)/0.00026) if r_red <= 0.279 else 0
            nh3 = max(0, (0.8 - r_red)/0.0015) if r_red <= 0.8 else 0
            no2 = max(0, (r_ox - 0.045)/6.13) if r_ox >= 1.1 else 0

            data.update({"mics_ox_adc": ox, "mics_red_adc": red, "mics_power": p, "mics_ratio_ox": r_ox, "mics_ratio_red": r_red,
                         "co_ppm": min(co, 1000), "ch4_ppm": min(ch4, 25000), "ethanol_ppm": min(eth, 500),
                         "h2_ppm": min(h2, 1000), "nh3_ppm": min(nh3, 500), "no2_ppm": min(no2, 10)})
        except Exception: pass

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
        except Exception: pass

    # MG811 (CO2)
    if mg811:
        try:
            raw_val = mg811.value
            volt = mg811.voltage
            # Semakin gas naik, voltage semakin turun.
            # Menggunakan math.pow 10 untuk kebalikan kurva logaritmik sensor
            calc_v = min(volt, MG811_V400)
            co2_ppm = 400.0 * math.pow(10, (MG811_V400 - calc_v) / MG811_DELTA)
            data.update({"mg811_raw": raw_val, "mg811_voltage": volt, "co2_ppm": co2_ppm})
        except Exception: pass

    # SHT41
    if sht41:
        try: 
            t, h = sht41.measurements
            data.update({"sht41_temperature": t, "sht41_humidity": h})
        except Exception: pass

    # BMP280
    if bmp280:
        try: data.update({"bmp280_temperature": bmp280.temperature, "bmp280_pressure": bmp280.pressure, "bmp280_altitude": bmp280.altitude})
        except Exception: pass

    return data

# ============================================================
# MAIN LOOP & SHUTDOWN
# ============================================================
def cleanup():
    LOG.info("Cleaning up hardware...")
    if pwm:
        try: pwm.off()
        except: pass
    if sps30: 
        try: sps30.stop_measurement()
        except: pass
    if sps30_transceiver:
        try: sps30_transceiver.close()
        except: pass
    if smbus:
        try: smbus.close()
        except: pass

def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Raspberry Pi Enviro Monitor Node")
    parser.add_argument("--url", default=os.getenv("ENVIRO_URL", "https://devel-ai.ub.ac.id/enviro/api/ingest"))
    parser.add_argument("--api-key", default=os.getenv("ENVIRO_API_KEY", ""))
    parser.add_argument("--device-id", default=os.getenv("ENVIRO_DEVICE_ID", "node-01"))
    parser.add_argument("--interval", type=float, default=float(os.getenv("ENVIRO_INTERVAL", "5")))
    parser.add_argument("--queue", default=os.getenv("ENVIRO_QUEUE", "enviro_queue.jsonl"))
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--print", dest="print_only", action="store_true", help="Hanya print, jangan upload API")
    args = parser.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")

    initialize_pwm()
    if not initialize_i2c():
        return 1
    
    initialize_sensors()

    # Setup CSV
    if not (os.path.isfile(LOG_FILE) and os.path.getsize(LOG_FILE) > 0):
        with open(LOG_FILE, "w", newline="") as f: csv.DictWriter(f, fieldnames=CSV_HEADER).writeheader()

    client = IngestClient(args.url, args.api_key, timeout=args.timeout)
    queue = None if args.print_only else PendingQueue(args.queue)

    stopping = {"value": False}
    def handle_signal(signum, frame):
        LOG.info("Menerima sinyal stop, menyelesaikan proses...")
        stopping["value"] = True

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    LOG.info("Sistem Monitoring Berjalan. Device: %s | Interval Sensor: %ds", args.device_id, args.interval)
    if not args.api_key and not args.print_only:
        LOG.warning("ENVIRO_API_KEY kosong! Data hanya masuk ke antrean dan CSV lokal.")

    backoff = 0.0
    next_attempt = 0.0
    
    # Variabel status manual PWM
    pwm_active = False
    pwm_last_switch = time.monotonic()

    try:
        last_sensor_read = 0.0

        while not stopping["value"]:
            now = time.monotonic()

            # --- KONTROL PWM ASINKRON ---
            if pwm and (now - pwm_last_switch >= PWM_CYCLE_TIME):
                if pwm_active:
                    pwm.value = 0 / 100.0  # Matikan
                    pwm_active = False
                    LOG.info("PWM GPIO %d: OFF (0%%)", PWM_PIN)
                else:
                    pwm.value = 40 / 100.0 # Nyalakan 40%
                    pwm_active = True
                    LOG.info("PWM GPIO %d: ON (40%%)", PWM_PIN)
                pwm_last_switch = now

            # --- PEMBACAAN DAN PENGIRIMAN SENSOR ---
            if now - last_sensor_read >= args.interval:
                last_sensor_read = now
                
                # 1. Baca Sensor & Update Tampilan
                raw = read_sensors()
                raw["timestamp"] = datetime.now().isoformat(timespec="seconds")
                
                co_ppm_str = f"{raw['co_ppm']:.1f}" if raw.get("co_ppm") is not None else "None"
                so2_ppm_str = f"{raw['so2_ppm']:.1f}" if raw.get("so2_ppm") is not None else "None"
                co2_ppm_str = f"{raw['co2_ppm']:.1f}" if raw.get("co2_ppm") is not None else "None"

                print("\n" + "=" * 65)
                print("          ENVIRONMENT MONITORING SYSTEM")
                print("=" * 65)
                print(f"Timestamp: {raw['timestamp']}")
                print(f"SPS30  -> PM2.5: {raw['pm2_5']} | PM10: {raw['pm10_0']}")
                print(f"MiCS   -> CO: {co_ppm_str} ppm | NO2: {raw['no2_ppm']} ppm")
                print(f"MQ-136 -> SO2: {so2_ppm_str} ppm | Volt: {raw['mq136_voltage']} V")
                print(f"MG-811 -> CO2: {co2_ppm_str} ppm | Volt: {raw['mg811_voltage']} V")
                print(f"SHT41  -> {raw['sht41_temperature']} C | {raw['sht41_humidity']} %")
                print(f"BMP280 -> {raw['bmp280_pressure']} hPa")
                print(f"PWM    -> {'ON (40%)' if pwm_active else 'OFF (0%)'}")
                print("=" * 65)

                # Simpan ke CSV lokal
                try:
                    with open(LOG_FILE, "a", newline="") as f:
                        csv.DictWriter(f, fieldnames=CSV_HEADER).writerow(raw)
                except Exception as e:
                    LOG.error("Gagal tulis CSV: %s", e)

                # 2. Build Dataclass & Masukkan ke Queue API
                reading = Reading(
                    gases={
                        "co": raw.get("co_ppm"), "ch4": raw.get("ch4_ppm"),
                        "c2h5oh": raw.get("ethanol_ppm"), "h2": raw.get("h2_ppm"),
                        "nh3": raw.get("nh3_ppm"), "no2": raw.get("no2_ppm"),
                        "co2": raw.get("co2_ppm"),
                        "so2": raw.get("so2_ppm") # Mengirimkan SO2 dalam bentuk PPM ke Dashboard
                    },
                    sps30={
                        "pm1": raw.get("pm1_0"), "pm25": raw.get("pm2_5"),
                        "pm4": raw.get("pm4_0"), "pm10": raw.get("pm10_0")
                    },
                    extra={
                        "so2_raw": raw.get("mq136_raw"),
                        "so2_voltage": raw.get("mq136_voltage"), # Tetap diikutkan untuk menjaga kompatibilitas web lama
                        "mg811_raw": raw.get("mg811_raw"),
                        "mg811_voltage": raw.get("mg811_voltage"),
                        "temp_sht": raw.get("sht41_temperature"),
                        "humidity": raw.get("sht41_humidity"),
                        "temp_bmp": raw.get("bmp280_temperature"),
                        "pressure": raw.get("bmp280_pressure"),
                        "altitude": raw.get("bmp280_altitude")
                    }
                )

                if not args.print_only and not reading.is_empty():
                    payload = reading.to_payload(args.device_id)
                    queue.add(payload)
                    
                    # 3. Proses Antrean ke Server
                    if now >= next_attempt:
                        try:
                            sent = queue.flush(client)
                            if sent: LOG.info("Terkirim %d data (sisa antrean %d)", sent, len(queue))
                            backoff = 0.0
                        except IngestError as exc:
                            if exc.fatal:
                                LOG.error("Ditolak server (Fatal): %s", exc)
                                stopping["value"] = True # Matikan karena API key salah
                            else:
                                backoff = min(60.0, max(5.0, backoff * 2 or 5.0))
                                next_attempt = now + backoff
                                LOG.warning("Gagal kirim: %s — coba lagi dalam %.0fs", exc, backoff)
            
            # Loop delay singkat agar tidak memonopoli CPU
            time.sleep(0.1)

    except Exception as e:
        LOG.error("Unexpected error in main loop: %s", e)
    finally:
        cleanup()
        if queue and client and args.api_key:
            try:
                sent = queue.flush(client)
                if sent: LOG.info("Cleanup terkirim %d data terakhir", sent)
            except Exception: pass

    return 0

if __name__ == "__main__":
    sys.exit(main())
