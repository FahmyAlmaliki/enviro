#!/usr/bin/env python3
"""Program dummy: kirim data sensor ACAK ke Enviro Monitor API.

Untuk menguji endpoint, API key, dan dashboard tanpa hardware sensor.
Format payload sama persis dengan enviro_node.py (versi final + kipas):
    POST {ENVIRO_URL}
    header  x-api-key: <ENVIRO_API_KEY>
    body    {"readings": [ {device_id, timestamp, gases{}, sps30{}, ...extra} ]}

Contoh pemakaian:
    python3 enviro_dummy.py                    # kirim terus tiap 2 detik
    python3 enviro_dummy.py --count 10         # kirim 10 data lalu berhenti
    python3 enviro_dummy.py --once             # kirim 1 data saja
    python3 enviro_dummy.py --batch 50 --once  # 1 request berisi 50 data
    python3 enviro_dummy.py --dry-run --once   # tampilkan payload, tidak dikirim
    python3 enviro_dummy.py --backfill 60      # isi data 60 menit ke belakang

Hanya memakai library bawaan Python (tidak perlu pip install).
"""

import argparse
import json
import math
import os
import random
import ssl
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path
from urllib import error, request

BASE_DIR = Path(__file__).resolve().parent


# ============================================================
# KONFIGURASI (dibaca dari node.env, sama dengan program utama)
# ============================================================

def load_env_file(filepath="node.env"):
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

ENVIRO_BASE_URL = os.getenv(
    "ENVIRO_BASE_URL", "https://enviro.ws2iotub.my.id/enviro"
).rstrip("/")
ENVIRO_URL = os.getenv("ENVIRO_URL", f"{ENVIRO_BASE_URL}/api/ingest")
ENVIRO_API_KEY = os.getenv("ENVIRO_API_KEY", "")
ENVIRO_TIMEOUT = float(os.getenv("ENVIRO_TIMEOUT", "5"))

# Sengaja BUKAN ENVIRO_DEVICE_ID, supaya data dummy tidak tercampur
# dengan data node asli di dashboard.
DUMMY_DEVICE_ID = os.getenv("ENVIRO_DUMMY_DEVICE_ID", "node-dummy")


# ============================================================
# GENERATOR DATA ACAK (random walk agar grafik terlihat realistis)
# ============================================================

class Walk:
    """Nilai yang berubah perlahan di sekitar titik tengah, dibatasi min-max."""

    def __init__(self, center, step, low, high):
        self.center, self.step = center, step
        self.low, self.high = low, high
        self.value = random.uniform(
            max(low, center - 3 * step), min(high, center + 3 * step)
        )

    def next(self):
        pull = (self.center - self.value) * 0.05  # tarik balik ke tengah
        self.value += random.gauss(0, self.step) + pull
        self.value = min(self.high, max(self.low, self.value))
        return self.value


class DummySensors:
    def __init__(self):
        # Kisaran mengikuti kondisi luar ruangan di Malang
        self.pm25 = Walk(center=25, step=2.0, low=2, high=250)
        self.co = Walk(center=3, step=0.5, low=0, high=50)
        self.nh3 = Walk(center=5, step=0.8, low=0, high=100)
        self.no2 = Walk(center=0.3, step=0.05, low=0, high=5)
        self.co2 = Walk(center=450, step=8, low=380, high=2000)
        self.so2 = Walk(center=0.5, step=0.08, low=0, high=20)
        self.temp = Walk(center=26, step=0.15, low=15, high=40)
        self.hum = Walk(center=75, step=0.6, low=30, high=100)
        self.press = Walk(center=1008, step=0.1, low=990, high=1025)

    def read(self):
        pm25 = self.pm25.next()
        pm1 = pm25 * random.uniform(0.65, 0.75)
        pm4 = pm25 * random.uniform(1.05, 1.15)
        pm10 = pm25 * random.uniform(1.15, 1.40)

        # Sesekali ada lonjakan gas (mis. asap kendaraan lewat)
        spike = random.random() < 0.05
        co = self.co.next() * (random.uniform(3, 8) if spike else 1)

        temp_sht = self.temp.next()
        pressure = self.press.next()

        # CO2 (MG-811): tegangan TURUN saat CO2 naik (rumus kebalikan enviro_node.py)
        co2 = self.co2.next()
        mg811_voltage = 2.6 - 0.26 * math.log10(co2 / 400.0)

        # SO2 (MQ-136): tegangan NAIK saat SO2 naik (rumus kebalikan enviro_node.py)
        so2 = self.so2.next()
        ratio = (max(so2, 0.01) / 40.44) ** (1 / -1.086)
        so2_voltage = 5.0 * 20.0 / (20.0 + ratio * 42.0)

        return {
            "gases": {
                "co": co,
                "ch4": random.choice([0, 0, 0, random.uniform(1000, 3000)]),
                "c2h5oh": random.choice([0, 0, random.uniform(10, 40)]),
                "h2": random.uniform(0, 10),
                "nh3": self.nh3.next(),
                "no2": self.no2.next(),
                "co2": co2,
                "so2": so2,
            },
            "sps30": {"pm1": pm1, "pm25": pm25, "pm4": pm4, "pm10": pm10},
            "extra": {
                "so2_raw": int(min(so2_voltage, 4.096) / 4.096 * 32767),  # ADS1115 gain 1
                "so2_voltage": so2_voltage,
                "mg811_raw": int(mg811_voltage / 4.096 * 32767),
                "mg811_voltage": mg811_voltage,
                "temp_sht": temp_sht,
                "humidity": self.hum.next(),
                "temp_bmp": temp_sht + random.uniform(0.5, 1.5),
                "pressure": pressure,
                "altitude": 44330 * (1 - (pressure / 1013.25) ** 0.1903),
            },
        }


def _utc(moment):
    return moment.astimezone(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def build_payload(sensors, device_id, moment):
    data = sensors.read()
    r2 = lambda d: {k: round(float(v), 2) for k, v in d.items()}
    payload = {
        "device_id": device_id,
        "timestamp": _utc(moment),
        "gases": r2(data["gases"]),
        "sps30": r2(data["sps30"]),
    }
    payload.update(r2(data["extra"]))
    return payload


# ============================================================
# PENGIRIMAN
# ============================================================

class _NoRedirect(request.HTTPRedirectHandler):
    # Redirect mengubah POST jadi GET -> lebih baik dilaporkan sebagai error
    def redirect_request(self, *args, **kwargs):
        return None


def make_opener(verify=True):
    context = ssl.create_default_context() if verify else ssl._create_unverified_context()
    return request.build_opener(_NoRedirect(), request.HTTPSHandler(context=context))


def send(opener, url, api_key, readings, timeout):
    """Return (berhasil, status, isi_respons)."""
    body = json.dumps({"readings": readings}, separators=(",", ":")).encode("utf-8")
    req = request.Request(
        url,
        data=body,
        method="POST",
        headers={
            "Content-Type": "application/json",
            "x-api-key": api_key,
            "User-Agent": "enviro-dummy/1.1",
        },
    )
    try:
        with opener.open(req, timeout=timeout) as resp:
            return True, resp.status, resp.read().decode("utf-8", "replace")[:300]
    except error.HTTPError as exc:
        try:
            detail = exc.read().decode("utf-8", "replace")[:300]
        except Exception:
            detail = ""
        if 300 <= exc.code < 400:
            detail = f"redirect ke {exc.headers.get('Location')} (cek ENVIRO_URL)"
        return False, exc.code, detail
    except error.URLError as exc:
        return False, None, f"tidak bisa terhubung: {exc.reason}"
    except (TimeoutError, OSError) as exc:
        return False, None, f"koneksi gagal: {exc}"


HINTS = {
    401: "API key ditolak -> cek ENVIRO_API_KEY",
    403: "API key tidak punya akses -> cek ENVIRO_API_KEY / device_id",
    404: "endpoint tidak ditemukan -> cek ENVIRO_URL",
    405: "method tidak diizinkan -> URL mungkin bukan endpoint ingest",
    413: "payload terlalu besar -> kecilkan --batch",
    422: "format data ditolak server -> cek field payload",
}


def main():
    parser = argparse.ArgumentParser(description="Kirim data sensor dummy ke Enviro Monitor API")
    parser.add_argument("--url", default=ENVIRO_URL, help=f"endpoint (default {ENVIRO_URL})")
    parser.add_argument("--api-key", default=ENVIRO_API_KEY, help="default dari ENVIRO_API_KEY")
    parser.add_argument("--device-id", default=DUMMY_DEVICE_ID, help=f"default {DUMMY_DEVICE_ID}")
    parser.add_argument("--interval", type=float, default=2.0, help="detik antar kiriman (default 2)")
    parser.add_argument("--count", type=int, default=0, help="jumlah kiriman, 0 = terus-menerus")
    parser.add_argument("--once", action="store_true", help="kirim sekali saja (= --count 1)")
    parser.add_argument("--batch", type=int, default=1, help="jumlah data per request (default 1)")
    parser.add_argument("--backfill", type=int, default=0, metavar="MENIT",
                        help="kirim data historis N menit ke belakang (1 data/menit), lalu keluar")
    parser.add_argument("--dry-run", action="store_true", help="tampilkan payload tanpa mengirim")
    parser.add_argument("--insecure", action="store_true", help="matikan verifikasi SSL (hanya untuk tes)")
    parser.add_argument("--seed", type=int, help="seed random agar hasil bisa diulang")
    args = parser.parse_args()

    if args.seed is not None:
        random.seed(args.seed)
    if args.once:
        args.count = 1
    args.batch = max(1, args.batch)

    if not args.api_key and not args.dry_run:
        print("[ERROR] ENVIRO_API_KEY belum diisi (node.env atau --api-key). "
              "Pakai --dry-run untuk melihat payload saja.")
        sys.exit(1)

    print("=" * 60)
    print("        ENVIRO MONITOR - PENGIRIM DATA DUMMY")
    print("=" * 60)
    print(f"Endpoint  : {args.url}")
    print(f"Device ID : {args.device_id}")
    print(f"Mode      : {'DRY-RUN (tidak dikirim)' if args.dry_run else 'KIRIM'}")
    print("Tekan CTRL+C untuk berhenti\n")

    sensors = DummySensors()
    opener = make_opener(verify=not args.insecure)
    stats = {"ok": 0, "gagal": 0, "data": 0}

    def deliver(readings):
        if args.dry_run:
            print(json.dumps(readings if len(readings) > 1 else readings[0], indent=2))
            stats["ok"] += 1
            stats["data"] += len(readings)
            return
        start = time.monotonic()
        ok, status, detail = send(opener, args.url, args.api_key, readings, ENVIRO_TIMEOUT)
        ms = (time.monotonic() - start) * 1000
        first = readings[0]
        info = (f"PM2.5={first['sps30']['pm25']:6.2f}  CO={first['gases']['co']:5.2f}  "
                f"CO2={first['gases']['co2']:6.1f}  SO2={first['gases']['so2']:4.2f}  "
                f"T={first['temp_sht']:5.2f}°C  RH={first['humidity']:5.1f}%")
        tag = f"{len(readings)} data" if len(readings) > 1 else info
        if ok:
            stats["ok"] += 1
            stats["data"] += len(readings)
            print(f"✅ [{datetime.now():%H:%M:%S}] HTTP {status} {ms:5.0f} ms | {tag}")
        else:
            stats["gagal"] += 1
            print(f"❌ [{datetime.now():%H:%M:%S}] HTTP {status or '-'} | {detail}")
            if status in HINTS:
                print(f"   ↳ {HINTS[status]}")

    try:
        if args.backfill > 0:
            now = datetime.now(timezone.utc)
            moments = [now - timedelta(minutes=m) for m in range(args.backfill, 0, -1)]
            print(f"[BACKFILL] {len(moments)} data, {args.batch} data per request")
            for i in range(0, len(moments), args.batch):
                chunk = moments[i:i + args.batch]
                deliver([build_payload(sensors, args.device_id, m) for m in chunk])
        else:
            sent = 0
            while args.count == 0 or sent < args.count:
                start = time.monotonic()
                now = datetime.now(timezone.utc)
                readings = [
                    build_payload(sensors, args.device_id,
                                  now - timedelta(seconds=args.interval * (args.batch - 1 - k)))
                    for k in range(args.batch)
                ]
                deliver(readings)
                sent += 1
                if args.count and sent >= args.count:
                    break
                time.sleep(max(0, args.interval - (time.monotonic() - start)))
    except KeyboardInterrupt:
        print("\n[STOP] Dihentikan pengguna")

    print(f"\nRingkasan: {stats['ok']} request berhasil ({stats['data']} data), "
          f"{stats['gagal']} gagal")
    sys.exit(0 if stats["gagal"] == 0 else 2)


if __name__ == "__main__":
    main()
