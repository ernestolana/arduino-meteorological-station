#!/usr/bin/env python3
"""
Arduino Uno R3 Meteorological Station v2.0 — Laptop Data Downloader & AI Dataset Builder

Connects to the Arduino Uno over USB Serial (or parses a saved serial dump), verifies
every row's CRC-16/CCITT checksum, infers exact UTC/Local/Unix timestamps backward
from (laptop_download_time, num_samples, sampling_interval_s), exports AI-ready
datasets (.csv, .jsonl, _manifest.json, and optional .parquet), and clears the
Arduino's non-volatile EEPROM memory only after disk write verification.

Usage:
  python3 download_weather_data.py --clear              # Auto-detect USB port, download & clear
  python3 download_weather_data.py --port COM3 --clear  # Explicit serial port
  python3 download_weather_data.py --set-interval 600   # Configure 10-min (24 h) logging interval
  python3 download_weather_data.py --serve              # Launch localhost:8765 Web Serial Studio
  python3 download_weather_data.py --from-dump dump.txt # Parse an offline serial dump text file
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import http.server
import json
import math
import os
import socketserver
import sys
import time
import webbrowser
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def crc16_ccitt(text: str) -> int:
    crc = 0xFFFF
    for b in text.encode("ascii"):
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def compute_dew_point_c(temp_c: float, rh_pct: float) -> float:
    rh_clamped = max(1.0, min(100.0, rh_pct))
    a, b = 17.27, 237.7
    alpha = ((a * temp_c) / (b + temp_c)) + math.log(rh_clamped / 100.0)
    return round((b * alpha) / (a - alpha), 2)


def compute_heat_index_c(temp_c: float, rh_pct: float) -> float:
    # Steadman / NOAA Rothfusz apparent temperature in Celsius
    t_f = temp_c * 1.8 + 32.0
    hi_f = 0.5 * (t_f + 61.0 + ((t_f - 68.0) * 1.2) + (rh_pct * 0.094))
    if hi_f >= 80.0:
        hi_f = (
            -42.379
            + 2.04901523 * t_f
            + 10.14333127 * rh_pct
            - 0.22475541 * t_f * rh_pct
            - 0.00683783 * t_f * t_f
            - 0.05481717 * rh_pct * rh_pct
            + 0.00122874 * t_f * t_f * rh_pct
            + 0.00085282 * t_f * rh_pct * rh_pct
            - 0.00000199 * t_f * t_f * rh_pct * rh_pct
        )
    return round((hi_f - 32.0) / 1.8, 2)


def parse_and_enrich_dump(
    lines: List[str],
    download_dt_local: Optional[dt.datetime] = None,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    """
    Validates CRC-16/CCITT on every row and infers sample timestamps from:
      t_k = T_download - (N - 1 - k) * sampling_interval_s
    for k = 0 .. N-1 (ordered oldest -> newest).
    """
    if download_dt_local is None:
        download_dt_local = dt.datetime.now().astimezone()

    in_dump = False
    meta: Dict[str, Any] = {}
    raw_rows: List[Tuple[str, str]] = []
    end_info: Dict[str, str] = {}

    for raw_line in lines:
        line = raw_line.strip()
        if not line:
            continue
        if line == "#BEGIN_DUMP":
            in_dump = True
            continue
        if not in_dump:
            continue
        if line.startswith("#META,"):
            for kv in line[6:].split(","):
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    meta[k.strip()] = v.strip()
        elif line.startswith("#COLS,"):
            continue
        elif line.startswith("#END_DUMP,"):
            for kv in line[10:].split(","):
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    end_info[k.strip()] = v.strip()
            break
        elif not line.startswith("#"):
            payload, sep, crc_hex = line.rpartition(",")
            if not sep:
                raise ValueError(f"Malformed dump row: {line}")
            calc_crc = crc16_ccitt(payload)
            if calc_crc != int(crc_hex, 16):
                raise ValueError(
                    f"CRC-16 mismatch on row '{payload}': expected {crc_hex}, computed {calc_crc:04X}"
                )
            raw_rows.append((payload, crc_hex))

    if not end_info:
        raise ValueError("Incomplete DUMP stream: missing #END_DUMP trailer.")

    expected_count = int(end_info.get("records", meta.get("records", "0")))
    if len(raw_rows) != expected_count:
        raise ValueError(f"Record count mismatch: header={expected_count}, received={len(raw_rows)}")

    stream_crc = 0xFFFF
    for payload, _ in raw_rows:
        for ch in payload.encode("ascii"):
            stream_crc ^= ch << 8
            for _ in range(8):
                stream_crc = (((stream_crc << 1) ^ 0x1021) & 0xFFFF) if (stream_crc & 0x8000) else ((stream_crc << 1) & 0xFFFF)

    expected_stream_crc = int(end_info["stream_crc16"], 16)
    if stream_crc != expected_stream_crc:
        raise ValueError(
            f"Stream CRC-16 mismatch: expected {expected_stream_crc:04X}, computed {stream_crc:04X}"
        )

    interval_s = int(meta.get("interval_s", "300"))
    ldr_fixed = float(meta.get("ldr_fixed_ohms", "10000"))
    ldr_r10 = float(meta.get("ldr_r10_ohms", "15000"))
    ldr_gamma = float(meta.get("ldr_gamma", "0.65"))
    ir_load = float(meta.get("ir_load_ohms", "10000"))
    ir_resp = float(meta.get("ir_resp", "1.0"))

    n_total = len(raw_rows)
    records: List[Dict[str, Any]] = []

    for k, (payload, _) in enumerate(raw_rows):
        parts = payload.split(",")
        seq_idx = int(parts[0])
        temp_lm35 = None if parts[1] == "NA" else round(float(parts[1]), 1)
        dht_rh = None if parts[2] == "NA" else int(parts[2])
        temp_dht = None if parts[3] == "NA" else int(parts[3])
        ldr_adc = int(parts[4])
        ir_norm_adc = int(parts[5])
        ir_sat = int(parts[6])
        vcc_mv = int(parts[7])

        # Timestamp inference: t_k = T_download - (N - 1 - k) * interval_s
        offset_back_s = (n_total - 1 - k) * interval_s
        sample_dt_local = download_dt_local - dt.timedelta(seconds=offset_back_s)
        sample_dt_utc = sample_dt_local.astimezone(dt.timezone.utc)
        unix_epoch_s = round(sample_dt_utc.timestamp(), 3)

        # Cyclical time-of-day encodings for ML models
        sec_of_day = (
            sample_dt_local.hour * 3600
            + sample_dt_local.minute * 60
            + sample_dt_local.second
        )
        angle = 2.0 * math.pi * (sec_of_day / 86400.0)
        sin_tod = round(math.sin(angle), 6)
        cos_tod = round(math.cos(angle), 6)

        # Psychrometrics
        ref_temp = temp_lm35 if temp_lm35 is not None else (float(temp_dht) if temp_dht is not None else None)
        dew_pt = compute_dew_point_c(ref_temp, float(dht_rh)) if (ref_temp is not None and dht_rh is not None) else None
        heat_idx = compute_heat_index_c(ref_temp, float(dht_rh)) if (ref_temp is not None and dht_rh is not None) else None

        # Optical transformations
        light_pct = round((ldr_adc * 100.0) / 1023.0, 1)
        if ldr_adc <= 0:
            r_ldr_ohms = None
            lux = 0.0
        elif ldr_adc >= 1022:
            r_ldr_ohms = 10.0
            lux = 99999.0
        else:
            r_ldr_ohms = round(ldr_fixed * ((1023.0 - ldr_adc) / ldr_adc), 1)
            lux = round(min(99999.0, 10.0 * math.pow(ldr_r10 / r_ldr_ohms, 1.0 / ldr_gamma)), 2)

        ir_mv = (ir_norm_adc * 5000.0) / 1023.0
        ir_ma = ir_mv / ir_load
        ir_ua = round(ir_ma * 1000.0, 2)
        ir_wm2 = round((ir_ma / ir_resp) * 10.0, 4)

        flags = []
        if dht_rh is None:
            flags.append("DHT_ERR")
        if ir_sat:
            flags.append("IR_SAT")
        quality_flag = "OK" if not flags else "|".join(flags)

        records.append({
            "sample_index": seq_idx,
            "timestamp_utc": sample_dt_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
            "timestamp_local": sample_dt_local.isoformat(timespec="seconds"),
            "unix_epoch_s": unix_epoch_s,
            "sin_time_of_day": sin_tod,
            "cos_time_of_day": cos_tod,
            "temp_lm35_c": temp_lm35,
            "temp_dht11_c": temp_dht,
            "rel_humidity_pct": dht_rh,
            "dew_point_c": dew_pt,
            "heat_index_c": heat_idx,
            "illuminance_lux": lux,
            "light_pct": light_pct,
            "ldr_resistance_ohms": r_ldr_ohms,
            "ir_irradiance_wm2": ir_wm2,
            "ir_photocurrent_ua": ir_ua,
            "supply_vcc_mv": vcc_mv,
            "ldr_adc_raw": ldr_adc,
            "ir_adc_5v_norm": ir_norm_adc,
            "dht11_valid": 0 if dht_rh is None else 1,
            "ir_saturated": ir_sat,
            "quality_flag": quality_flag,
        })

    summary = {
        "firmware_version": meta.get("fw", "2.0"),
        "download_timestamp_local": download_dt_local.isoformat(timespec="seconds"),
        "download_timestamp_utc": download_dt_local.astimezone(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "sampling_interval_s": interval_s,
        "num_samples": n_total,
        "buffer_capacity": int(meta.get("capacity", "144")),
        "covered_duration_hours": round((max(0, n_total - 1) * interval_s) / 3600.0, 3),
        "timestamp_inference_formula": "t_k = T_download - (N - 1 - k) * sampling_interval_s",
        "stream_crc16": f"{stream_crc:04X}",
        "calibration": {
            "ldr_fixed_ohms": ldr_fixed,
            "ldr_r10_ohms": ldr_r10,
            "ldr_gamma": ldr_gamma,
            "ir_load_ohms": ir_load,
            "ir_responsivity_ma_per_mw_cm2": ir_resp,
        },
    }
    return summary, records


def export_ai_datasets(
    summary: Dict[str, Any],
    records: List[Dict[str, Any]],
    out_dir: Path,
    append_master: bool = True,
) -> Dict[str, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.fromisoformat(summary["download_timestamp_local"]).strftime("%Y%m%d_%H%M%S")
    stem = f"meteo_session_{stamp}"

    csv_path = out_dir / f"{stem}.csv"
    jsonl_path = out_dir / f"{stem}.jsonl"
    manifest_path = out_dir / f"{stem}_manifest.json"

    fieldnames = [
        "sample_index", "timestamp_utc", "timestamp_local", "unix_epoch_s",
        "sin_time_of_day", "cos_time_of_day", "temp_lm35_c", "temp_dht11_c",
        "rel_humidity_pct", "dew_point_c", "heat_index_c", "illuminance_lux",
        "light_pct", "ldr_resistance_ohms", "ir_irradiance_wm2", "ir_photocurrent_ua",
        "supply_vcc_mv", "ldr_adc_raw", "ir_adc_5v_norm", "dht11_valid",
        "ir_saturated", "quality_flag",
    ]

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in records:
            writer.writerow({k: ("" if row[k] is None else row[k]) for k in fieldnames})
        f.flush()
        os.fsync(f.fileno())

    with open(jsonl_path, "w", encoding="utf-8") as f:
        for row in records:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
        f.flush()
        os.fsync(f.fileno())

    sha256_csv = hashlib.sha256(csv_path.read_bytes()).hexdigest()
    exported: Dict[str, Path] = {"csv": csv_path, "jsonl": jsonl_path, "manifest": manifest_path}

    # Optional Parquet export if pandas + pyarrow/fastparquet are installed
    try:
        import pandas as pd  # type: ignore
        parquet_path = out_dir / f"{stem}.parquet"
        pd.DataFrame(records).to_parquet(parquet_path, index=False)
        exported["parquet"] = parquet_path
    except Exception:
        pass

    if append_master and records:
        master_csv = out_dir / "meteo_master_dataset.csv"
        write_hdr = not master_csv.exists()
        with open(master_csv, "a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            if write_hdr:
                writer.writeheader()
            for row in records:
                writer.writerow({k: ("" if row[k] is None else row[k]) for k in fieldnames})
        exported["master_csv"] = master_csv

    manifest = {
        **summary,
        "files": {k: p.name for k, p in exported.items() if k != "manifest"},
        "csv_sha256": sha256_csv,
        "features": fieldnames,
    }
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
        f.flush()
        os.fsync(f.fileno())

    return exported


def auto_detect_serial_port() -> str:
    try:
        import serial.tools.list_ports  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "pyserial is not installed. Run 'pip install pyserial' or use '--serve' to open the browser Web Serial app."
        ) from exc

    ports = list(serial.tools.list_ports.comports())
    if not ports:
        raise RuntimeError("No serial ports detected. Check that the Arduino Uno USB-B cable is plugged in.")

    for p in ports:
        desc = f"{p.device} {p.description} {p.manufacturer or ''}".lower()
        if any(k in desc for k in ("arduino", "ch340", "usbmodem", "ttyacm", "16u2", "2341")):
            return p.device
    return ports[0].device


def download_from_arduino_usb(
    port: str,
    baud: int,
    out_dir: Path,
    clear_after: bool,
    set_interval: Optional[int],
    commit_test: bool,
) -> None:
    import serial  # type: ignore

    if port == "auto":
        port = auto_detect_serial_port()

    print(f"[1/4] Connecting to Arduino Uno on {port} @ {baud} baud (waiting for DTR boot)...")
    with serial.Serial(port, baudrate=baud, timeout=3.0) as ser:
        deadline = time.time() + 4.5
        while time.time() < deadline:
            raw = ser.readline().decode("ascii", errors="replace").strip()
            if raw.startswith("#READY"):
                print(f"      Arduino ready: {raw}")
                break

        ser.reset_input_buffer()

        if commit_test:
            ser.write(b"COMMIT_NOW\n")
            print("       Forced immediate sample:", ser.readline().decode("ascii", errors="replace").strip())

        if set_interval is not None:
            ser.write(f"INTERVAL {set_interval}\n".encode("ascii"))
            resp = ser.readline().decode("ascii", errors="replace").strip()
            print(f"      Interval updated: {resp}")
            return

        print("[2/4] Requesting non-volatile EEPROM dump (DUMP)...")
        download_clock = dt.datetime.now().astimezone()
        ser.write(b"DUMP\n")

        dump_lines: List[str] = []
        end_deadline = time.time() + 10.0
        while time.time() < end_deadline:
            line = ser.readline().decode("ascii", errors="replace").strip()
            if not line:
                continue
            dump_lines.append(line)
            if line.startswith("#END_DUMP,"):
                break

        print("[3/4] Verifying CRC-16 checksums & inferring timestamps...")
        summary, records = parse_and_enrich_dump(dump_lines, download_clock)
        if not records:
            print("      Arduino EEPROM currently holds 0 stored records. Nothing to export.")
            return

        exported = export_ai_datasets(summary, records, out_dir=out_dir)
        print(f"      Saved {len(records)} records ({summary['covered_duration_hours']} h span):")
        for kind, path in exported.items():
            print(f"        - {kind}: {path}")

        if clear_after:
            print("[4/4] Verified disk write. Sending CLEAR to erase Arduino EEPROM...")
            ser.write(b"CLEAR\n")
            c_resp = ser.readline().decode("ascii", errors="replace").strip()
            print(f"      Arduino confirmation: {c_resp}")
        else:
            print("[4/4] Kept records in Arduino EEPROM (pass --clear to erase after download).")


def serve_web_studio(port_num: int = 8765) -> None:
    here = Path(__file__).resolve().parent
    os.chdir(here)
    url = f"http://localhost:{port_num}/weather_station_downloader.html"
    print(f"Serving Web Serial AI Dataset Studio at {url} (Press Ctrl+C to stop)")
    try:
        webbrowser.open(url)
    except Exception:
        pass
    with socketserver.TCPServer(("127.0.0.1", port_num), http.server.SimpleHTTPRequestHandler) as httpd:
        httpd.serve_forever()


def main() -> None:
    parser = argparse.ArgumentParser(description="Download & timestamp Arduino Uno Meteorological Station EEPROM logs.")
    parser.add_argument("--port", default="auto", help="Serial port (e.g., COM3, /dev/ttyACM0, or 'auto')")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--out-dir", default="datasets", help="Output folder for AI datasets (default: ./datasets)")
    parser.add_argument("--clear", action="store_true", help="Clear Arduino EEPROM after verified save to disk")
    parser.add_argument("--set-interval", type=int, default=None, help="Set logging period in seconds (10..3600) and reset buffer")
    parser.add_argument("--test-sample", action="store_true", help="Commit one immediate sample before downloading")
    parser.add_argument("--from-dump", default=None, help="Parse an offline text file containing #BEGIN_DUMP..#END_DUMP")
    parser.add_argument("--serve", action="store_true", help="Launch localhost Web Serial app in browser")
    args = parser.parse_args()

    if args.serve:
        serve_web_studio()
        return

    out_dir = Path(args.out_dir)
    if args.from_dump:
        lines = Path(args.from_dump).read_text(encoding="utf-8").splitlines()
        summary, records = parse_and_enrich_dump(lines)
        exported = export_ai_datasets(summary, records, out_dir=out_dir)
        print(f"Parsed {len(records)} CRC-verified records from {args.from_dump}:")
        for kind, p in exported.items():
            print(f"  - {kind}: {p}")
        return

    download_from_arduino_usb(
        port=args.port,
        baud=args.baud,
        out_dir=out_dir,
        clear_after=args.clear,
        set_interval=args.set_interval,
        commit_test=args.test_sample,
    )


if __name__ == "__main__":
    main()
