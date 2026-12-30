#!/usr/bin/env python3
"""
Arduino Uno R3 Meteorological Station v2.1 — Zero-Dependency Data Downloader & AI Dataset Builder

Works out of the box on stock Python 3.x across Windows (COMx via built-in Win32 ctypes/winreg),
Linux (/dev/ttyACM* via built-in POSIX termios), and macOS (/dev/cu.usbmodem* via termios)
WITH ZERO THIRD-PARTY PIP PACKAGES REQUIRED (uses pyserial automatically if installed, and
falls back transparently to native OS serial APIs when pyserial is absent).

Usage on Windows / macOS / Linux:
  python download_weather_data.py --clear               # Auto-detect COM7 / ttyACM0, download & clear
  python download_weather_data.py --port COM7 --clear   # Explicit serial port
  python download_weather_data.py --test-sample --clear # Force immediate sample, download & clear
  python download_weather_data.py --set-interval 600    # Set 10-min (24 h) logging period
  python download_weather_data.py --serve               # Launch localhost:8765 Web Serial Studio
"""

from __future__ import annotations

import argparse
import csv
import ctypes
import datetime as dt
import glob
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


# ============================================================================
# ZERO-DEPENDENCY CROSS-PLATFORM SERIAL DRIVER (PySerial + Win32 + POSIX)
# ============================================================================

class NativeWindowsSerial:
    """Pure Python stdlib Win32 serial driver via ctypes.windll.kernel32 (64-bit Python 3.13 safe)."""

    GENERIC_READ = 0x80000000
    GENERIC_WRITE = 0x40000000
    OPEN_EXISTING = 3
    ERROR_ACCESS_DENIED = 5
    PURGE_RXCLEAR = 0x0008
    PURGE_TXCLEAR = 0x0004
    SETDTR = 5
    CLRDTR = 6

    class COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", ctypes.c_uint32),
            ("ReadTotalTimeoutMultiplier", ctypes.c_uint32),
            ("ReadTotalTimeoutConstant", ctypes.c_uint32),
            ("WriteTotalTimeoutMultiplier", ctypes.c_uint32),
            ("WriteTotalTimeoutConstant", ctypes.c_uint32),
        ]

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 3.0, kernel32: Any = None) -> None:
        from ctypes import wintypes

        self.port = port
        self.timeout = timeout
        self._k32 = kernel32 if kernel32 is not None else ctypes.WinDLL("kernel32", use_last_error=True)
        self._configure_prototypes(wintypes)

        dev_path = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
        handle = self._k32.CreateFileW(
            dev_path,
            self.GENERIC_READ | self.GENERIC_WRITE,
            0,
            None,
            self.OPEN_EXISTING,
            0,
            None,
        )
        invalid = ctypes.c_void_p(-1).value
        if handle is None or handle == invalid or handle == 0:
            err = self._get_last_error()
            if err == self.ERROR_ACCESS_DENIED:
                raise RuntimeError(
                    f"Cannot open {port} (Windows Access Denied / Error 5). "
                    f"Close the Serial Monitor tab in Arduino IDE (or any other program using {port}) and run again."
                )
            raise RuntimeError(f"Failed to open serial port {port} (WinError {err}). Check USB cable and port name.")

        self._handle = handle
        try:
            dcb_buf = (ctypes.c_byte * 64)()
            ctypes.cast(dcb_buf, ctypes.POINTER(ctypes.c_uint32))[0] = 28  # sizeof(DCB)
            if not self._k32.GetCommState(self._handle, ctypes.byref(dcb_buf)):
                raise RuntimeError(f"GetCommState failed on {port} (WinError {self._get_last_error()})")

            spec = f"baud={baudrate} parity=N data=8 stop=1 dtr=on rts=on"
            if not self._k32.BuildCommDCBW(spec, ctypes.byref(dcb_buf)):
                raise RuntimeError(f"BuildCommDCBW failed on {port} (WinError {self._get_last_error()})")

            if not self._k32.SetCommState(self._handle, ctypes.byref(dcb_buf)):
                raise RuntimeError(f"SetCommState failed on {port} (WinError {self._get_last_error()})")

            # Pulse DTR cleanly so Arduino Uno R3 resets deterministically like standard Serial tools
            self._k32.EscapeCommFunction(self._handle, self.CLRDTR)
            time.sleep(0.05)
            self._k32.EscapeCommFunction(self._handle, self.SETDTR)

            ms = max(50, int(timeout * 1000))
            timeouts = self.COMMTIMEOUTS(50, 0, min(ms, 250), 0, ms)
            if not self._k32.SetCommTimeouts(self._handle, ctypes.byref(timeouts)):
                raise RuntimeError(f"SetCommTimeouts failed on {port} (WinError {self._get_last_error()})")

            self.reset_input_buffer()
        except Exception:
            self.close()
            raise

    def _get_last_error(self) -> int:
        if hasattr(self._k32, "GetLastError"):
            return int(self._k32.GetLastError())
        return int(getattr(ctypes, "get_last_error", lambda: 0)())

    def _configure_prototypes(self, wintypes: Any) -> None:
        self._k32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
            wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
        ]
        self._k32.CreateFileW.restype = wintypes.HANDLE
        self._k32.CloseHandle.argtypes = [wintypes.HANDLE]
        self._k32.CloseHandle.restype = wintypes.BOOL
        self._k32.GetCommState.argtypes = [wintypes.HANDLE, wintypes.LPVOID]
        self._k32.GetCommState.restype = wintypes.BOOL
        self._k32.BuildCommDCBW.argtypes = [wintypes.LPCWSTR, wintypes.LPVOID]
        self._k32.BuildCommDCBW.restype = wintypes.BOOL
        self._k32.SetCommState.argtypes = [wintypes.HANDLE, wintypes.LPVOID]
        self._k32.SetCommState.restype = wintypes.BOOL
        self._k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(self.COMMTIMEOUTS)]
        self._k32.SetCommTimeouts.restype = wintypes.BOOL
        self._k32.EscapeCommFunction.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        self._k32.EscapeCommFunction.restype = wintypes.BOOL
        self._k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        self._k32.PurgeComm.restype = wintypes.BOOL
        self._k32.ReadFile.argtypes = [
            wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
        ]
        self._k32.ReadFile.restype = wintypes.BOOL
        self._k32.WriteFile.argtypes = [
            wintypes.HANDLE, wintypes.LPCVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
        ]
        self._k32.WriteFile.restype = wintypes.BOOL

    def reset_input_buffer(self) -> None:
        if self._handle:
            self._k32.PurgeComm(self._handle, self.PURGE_RXCLEAR | self.PURGE_TXCLEAR)

    def write(self, data: bytes) -> int:
        from ctypes import wintypes

        written = wintypes.DWORD(0)
        ok = self._k32.WriteFile(self._handle, data, len(data), ctypes.byref(written), None)
        if not ok:
            raise RuntimeError(f"WriteFile failed on {self.port} (WinError {self._get_last_error()})")
        return int(written.value)

    def readline(self) -> bytes:
        from ctypes import wintypes

        out = bytearray()
        deadline = time.monotonic() + self.timeout
        ch = (ctypes.c_char * 1)()
        got = wintypes.DWORD(0)
        while time.monotonic() < deadline:
            ok = self._k32.ReadFile(self._handle, ch, 1, ctypes.byref(got), None)
            if not ok:
                raise RuntimeError(f"ReadFile failed on {self.port} (WinError {self._get_last_error()})")
            if got.value == 1:
                b = ch.raw[0]
                out.append(b)
                if b == 0x0A:  # '\n'
                    break
        return bytes(out)

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._k32.CloseHandle(self._handle)
            self._handle = None

    def __enter__(self) -> "NativeWindowsSerial":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()


class NativePosixSerial:
    """Pure Python stdlib POSIX (Linux / macOS) serial driver via termios + select."""

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 3.0) -> None:
        import termios

        self.port = port
        self.timeout = timeout
        self._fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            baud_map = {
                9600: termios.B9600,
                19200: termios.B19200,
                38400: termios.B38400,
                57600: termios.B57600,
                115200: termios.B115200,
            }
            b_const = baud_map.get(baudrate, termios.B115200)
            attrs = termios.tcgetattr(self._fd)
            attrs[0] = 0  # iflag: raw
            attrs[1] = 0  # oflag: raw
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0  # lflag: non-canonical, no echo
            attrs[4] = b_const
            attrs[5] = b_const
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
            self.reset_input_buffer()
        except Exception:
            self.close()
            raise

    def reset_input_buffer(self) -> None:
        import termios

        if self._fd >= 0:
            try:
                termios.tcflush(self._fd, termios.TCIFLUSH)
            except Exception:
                pass

    def write(self, data: bytes) -> int:
        import select

        total = 0
        while total < len(data):
            _, wlist, _ = select.select([], [self._fd], [], self.timeout)
            if not wlist:
                raise RuntimeError(f"Write timeout on {self.port}")
            total += os.write(self._fd, data[total:])
        return total

    def readline(self) -> bytes:
        import select

        out = bytearray()
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            rem = max(0.01, min(0.25, deadline - time.monotonic()))
            rlist, _, _ = select.select([self._fd], [], [], rem)
            if not rlist:
                continue
            chunk = os.read(self._fd, 1)
            if not chunk:
                continue
            out.extend(chunk)
            if chunk == b"\n":
                break
        return bytes(out)

    def close(self) -> None:
        if getattr(self, "_fd", -1) >= 0:
            os.close(self._fd)
            self._fd = -1

    def __enter__(self) -> "NativePosixSerial":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()


def open_serial_connection(port: str, baudrate: int, timeout: float = 3.0) -> Any:
    """Uses pyserial if installed, otherwise uses built-in Win32 or POSIX stdlib driver."""
    try:
        import serial  # type: ignore
        if serial is not None and hasattr(serial, "Serial"):
            return serial.Serial(port, baudrate=baudrate, timeout=timeout)
    except Exception:
        pass

    if os.name == "nt":
        return NativeWindowsSerial(port, baudrate=baudrate, timeout=timeout)
    return NativePosixSerial(port, baudrate=baudrate, timeout=timeout)


def _discover_windows_ports(winreg_mod: Any = None) -> List[Tuple[str, str]]:
    """Enumerates active Windows COM ports and friendly USB names via stdlib winreg."""
    if winreg_mod is None:
        import winreg as winreg_mod  # type: ignore

    active_ports: List[str] = []
    try:
        with winreg_mod.OpenKey(winreg_mod.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
            idx = 0
            while True:
                try:
                    _, val, _ = winreg_mod.EnumValue(key, idx)
                    if isinstance(val, str) and val.upper().startswith("COM"):
                        active_ports.append(val)
                    idx += 1
                except OSError:
                    break
    except OSError:
        pass

    friendly_map: Dict[str, str] = {}
    try:
        with winreg_mod.OpenKey(winreg_mod.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Enum\USB") as usb_root:
            i = 0
            while True:
                try:
                    vid_pid = winreg_mod.EnumKey(usb_root, i)
                    i += 1
                except OSError:
                    break
                try:
                    with winreg_mod.OpenKey(usb_root, vid_pid) as dev_key:
                        j = 0
                        while True:
                            try:
                                inst = winreg_mod.EnumKey(dev_key, j)
                                j += 1
                            except OSError:
                                break
                            try:
                                with winreg_mod.OpenKey(dev_key, inst) as inst_key:
                                    fname = ""
                                    try:
                                        fname, _ = winreg_mod.QueryValueEx(inst_key, "FriendlyName")
                                    except OSError:
                                        pass
                                    with winreg_mod.OpenKey(inst_key, "Device Parameters") as dp_key:
                                        pname, _ = winreg_mod.QueryValueEx(dp_key, "PortName")
                                        if isinstance(pname, str):
                                            friendly_map[pname.upper()] = f"{vid_pid} {fname}".strip()
                            except OSError:
                                continue
                except OSError:
                    continue
    except OSError:
        pass

    results: List[Tuple[str, str]] = []
    for p in active_ports:
        results.append((p, friendly_map.get(p.upper(), "")))
    return results


def auto_detect_serial_port() -> str:
    """Finds the Arduino Uno serial port across Windows, Linux, and macOS with zero pip dependencies."""
    # 1. Try pyserial port metadata if installed
    try:
        import serial.tools.list_ports  # type: ignore
        ports = list(serial.tools.list_ports.comports())
        if ports:
            for p in ports:
                desc = f"{p.device} {p.description} {p.manufacturer or ''}".lower()
                if any(k in desc for k in ("arduino", "ch340", "usbmodem", "ttyacm", "16u2", "2341", "2a03")):
                    return p.device
            return ports[0].device
    except Exception:
        pass

    # 2. Windows stdlib winreg discovery (prioritizes Arduino VID_2341 / CH340 over Bluetooth COM ports)
    if os.name == "nt":
        candidates = _discover_windows_ports()
        if not candidates:
            raise RuntimeError(
                "No active COM ports found in Windows. Verify the Arduino Uno USB-B cable is plugged in, "
                "or specify '--port COM7' explicitly."
            )
        usb_keywords = ("arduino", "vid_2341", "vid_2a03", "vid_1a86", "ch340", "usb serial", "usbser")
        ranked = sorted(
            candidates,
            key=lambda item: (
                0 if any(k in item[1].lower() for k in usb_keywords) else (1 if item[1] else 2),
                -int(item[0][3:]) if item[0][3:].isdigit() else 0,
            ),
        )
        return ranked[0][0]

    # 3. Linux & macOS stdlib glob discovery
    patterns = [
        "/dev/ttyACM*",
        "/dev/ttyUSB*",
        "/dev/cu.usbmodem*",
        "/dev/cu.usbserial*",
        "/dev/cu.wchusbserial*",
    ]
    for pat in patterns:
        matches = sorted(glob.glob(pat))
        if matches:
            return matches[0]

    raise RuntimeError(
        "No Arduino USB serial port detected automatically. Pass '--port COM7' (Windows) or '--port /dev/ttyACM0' (Linux)."
    )


# ============================================================================
# CRC-16, TIMESTAMP INFERENCE & AI DATASET EXPORT
# ============================================================================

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
    Validates CRC-16/CCITT on every row and infers sample timestamps backward from:
      t_k = T_download - age_s - (N - 1 - k) * sampling_interval_s
    where age_s (preserved in .noinit SRAM across USB DTR reset, 0 after cold power-off)
    is the sub-interval age of the newest stored sample.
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
    age_s = int(meta.get("age_s", "0"))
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

        offset_back_s = age_s + (n_total - 1 - k) * interval_s
        sample_dt_local = download_dt_local - dt.timedelta(seconds=offset_back_s)
        sample_dt_utc = sample_dt_local.astimezone(dt.timezone.utc)
        unix_epoch_s = round(sample_dt_utc.timestamp(), 3)

        sec_of_day = (
            sample_dt_local.hour * 3600
            + sample_dt_local.minute * 60
            + sample_dt_local.second
        )
        angle = 2.0 * math.pi * (sec_of_day / 86400.0)
        sin_tod = round(math.sin(angle), 6)
        cos_tod = round(math.cos(angle), 6)

        ref_temp = temp_lm35 if temp_lm35 is not None else (float(temp_dht) if temp_dht is not None else None)
        dew_pt = compute_dew_point_c(ref_temp, float(dht_rh)) if (ref_temp is not None and dht_rh is not None) else None
        heat_idx = compute_heat_index_c(ref_temp, float(dht_rh)) if (ref_temp is not None and dht_rh is not None) else None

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
        "firmware_version": meta.get("fw", "2.1"),
        "download_timestamp_local": download_dt_local.isoformat(timespec="seconds"),
        "download_timestamp_utc": download_dt_local.astimezone(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "sampling_interval_s": interval_s,
        "latest_sample_age_s": age_s,
        "num_samples": n_total,
        "buffer_capacity": int(meta.get("capacity", "144")),
        "covered_duration_hours": round((max(0, n_total - 1) * interval_s) / 3600.0, 3),
        "timestamp_inference_formula": "t_k = T_download - age_s - (N - 1 - k) * sampling_interval_s",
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

    try:
        import pandas as pd  # type: ignore
        if pd is not None:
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


def download_from_arduino_usb(
    port: str,
    baud: int,
    out_dir: Path,
    clear_after: bool,
    set_interval: Optional[int],
    commit_test: bool,
) -> None:
    if port == "auto":
        port = auto_detect_serial_port()

    print(f"[1/4] Connecting to Arduino Uno on {port} @ {baud} baud (waiting for DTR boot)...")
    with open_serial_connection(port, baudrate=baud, timeout=3.5) as ser:
        ready_seen = False
        deadline = time.monotonic() + 4.5
        while time.monotonic() < deadline:
            raw = ser.readline().decode("ascii", errors="replace").strip()
            if raw.startswith("#READY") or raw.startswith("#STATUS"):
                print(f"      Arduino ready: {raw}")
                ready_seen = True
                break

        if not ready_seen:
            # Board did not reset on open (e.g., POSIX non-DTR open or warm port): probe STATUS explicitly
            ser.reset_input_buffer()
            ser.write(b"STATUS\n")
            probe_deadline = time.monotonic() + 2.5
            while time.monotonic() < probe_deadline:
                raw = ser.readline().decode("ascii", errors="replace").strip()
                if raw.startswith("#STATUS") or raw.startswith("#READY"):
                    print(f"      Arduino ready: {raw}")
                    ready_seen = True
                    break

        if not ready_seen:
            raise RuntimeError(
                f"No response from {port} at {baud} baud. Verify v2.1 firmware is flashed and baud rate matches 115200."
            )

        if commit_test:
            ser.write(b"COMMIT_NOW\n")
            c_deadline = time.monotonic() + 3.0
            while time.monotonic() < c_deadline:
                c_line = ser.readline().decode("ascii", errors="replace").strip()
                if c_line.startswith("#COMMITTED"):
                    print(f"      Forced immediate sample: {c_line}")
                    break

        if set_interval is not None:
            ser.write(f"INTERVAL {set_interval}\n".encode("ascii"))
            i_deadline = time.monotonic() + 3.0
            while time.monotonic() < i_deadline:
                resp = ser.readline().decode("ascii", errors="replace").strip()
                if resp.startswith("#INTERVAL_SET") or resp.startswith("#ERR"):
                    print(f"      Interval updated: {resp}")
                    break
            return

        print("[2/4] Requesting non-volatile EEPROM dump (DUMP)...")
        download_clock = dt.datetime.now().astimezone()
        ser.write(b"DUMP\n")

        dump_lines: List[str] = []
        end_deadline = time.monotonic() + 10.0
        while time.monotonic() < end_deadline:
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
        print(f"      Saved {len(records)} records ({summary['covered_duration_hours']} h span, age_s={summary['latest_sample_age_s']}s):")
        for kind, path in exported.items():
            print(f"        - {kind}: {path}")

        if clear_after:
            print("[4/4] Verified disk write. Sending CLEAR to erase Arduino EEPROM...")
            ser.write(b"CLEAR\n")
            clr_deadline = time.monotonic() + 3.5
            while time.monotonic() < clr_deadline:
                c_resp = ser.readline().decode("ascii", errors="replace").strip()
                if c_resp.startswith("#CLEARED"):
                    print(f"      Arduino confirmation: {c_resp}")
                    break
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
    parser = argparse.ArgumentParser(description="Zero-dependency downloader for Arduino Uno Meteorological Station EEPROM logs.")
    parser.add_argument("--port", default="auto", help="Serial port (e.g., COM7, /dev/ttyACM0, or 'auto')")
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
    try:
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
    except RuntimeError as err:
        print(f"\n[ERROR] {err}\n", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
