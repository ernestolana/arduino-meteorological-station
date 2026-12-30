#!/usr/bin/env python3
"""Zero-dependency POSIX PTY & Windows x64 Win32 ctypes/winreg certification suite."""
import ctypes
import os
import pty
import subprocess
import sys
import tempfile
import termios
import time
import tty
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.modules["serial"] = None  # Strictly forbid pyserial to certify zero-dependency execution
sys.path.insert(0, str(REPO_ROOT / "tools"))
import download_weather_data as dwd  # noqa: E402


def test_windows_win32_and_winreg() -> None:
    class FakeKey:
        def __init__(self, values=None, subkeys=None):
            self.values = values or []
            self.subkeys = subkeys or {}
        def __enter__(self): return self
        def __exit__(self, *a): pass

    class FakeWinReg:
        HKEY_LOCAL_MACHINE = 1
        TREE = {
            r"HARDWARE\DEVICEMAP\SERIALCOMM": FakeKey(values=[
                ("BthModem0", "COM3"), ("BthModem1", "COM4"), (r"\Device\USBSER000", "COM7"),
            ]),
            r"SYSTEM\CurrentControlSet\Enum\USB": FakeKey(subkeys={
                "VID_2341&PID_0043": FakeKey(subkeys={
                    "85735313231351C0E1B0": FakeKey(
                        values=[("FriendlyName", "Arduino Uno (COM7)")],
                        subkeys={"Device Parameters": FakeKey(values=[("PortName", "COM7")])},
                    )
                })
            }),
        }
        def OpenKey(self, root, path):
            if isinstance(root, FakeKey):
                if path in root.subkeys: return root.subkeys[path]
                raise OSError("missing")
            if path in self.TREE: return self.TREE[path]
            raise OSError("missing")
        def EnumValue(self, key, idx):
            if idx >= len(key.values): raise OSError("end")
            return (key.values[idx][0], key.values[idx][1], 1)
        def EnumKey(self, key, idx):
            keys = list(key.subkeys.keys())
            if idx >= len(keys): raise OSError("end")
            return keys[idx]
        def QueryValueEx(self, key, name):
            for n, v in key.values:
                if n == name: return (v, 1)
            raise OSError("missing")

    ports = dwd._discover_windows_ports(FakeWinReg())
    assert ("COM7", "VID_2341&PID_0043 Arduino Uno (COM7)") in ports

    class FakeFn:
        def __init__(self, impl): self.impl = impl; self.argtypes = None; self.restype = None
        def __call__(self, *args): return self.impl(*args)

    class FakeKernel32:
        def __init__(self, err_code=0):
            self.rx = bytearray(b"#READY,fw=2.1,records=1\r\n")
            self.tx = bytearray()
            self.closed = False
            self.err_code = err_code
            self.GetLastError = FakeFn(lambda: self.err_code)
            self.CreateFileW = FakeFn(self._create)
            self.CloseHandle = FakeFn(self._close)
            self.GetCommState = FakeFn(lambda h, p: 1)
            self.BuildCommDCBW = FakeFn(lambda s, p: 1)
            self.SetCommState = FakeFn(lambda h, p: 1)
            self.SetCommTimeouts = FakeFn(lambda h, p: 1)
            self.EscapeCommFunction = FakeFn(lambda h, f: 1)
            self.PurgeComm = FakeFn(lambda h, f: 1)
            self.WriteFile = FakeFn(self._write)
            self.ReadFile = FakeFn(self._read)

        def _create(self, path, access, share, sec, disp, flags, tmpl):
            assert path == r"\\.\COM7"
            if self.err_code:
                return ctypes.c_void_p(-1).value
            return 0x000001A2B3C4D5E0

        def _close(self, h):
            assert h == 0x000001A2B3C4D5E0
            self.closed = True
            return 1

        def _write(self, h, data, length, written_ptr, ov):
            self.tx.extend(data[:length])
            written_ptr._obj.value = length
            return 1

        def _read(self, h, buf, length, got_ptr, ov):
            if self.rx:
                buf[0] = self.rx.pop(0)
                got_ptr._obj.value = 1
            else:
                got_ptr._obj.value = 0
            return 1

    fk = FakeKernel32()
    with dwd.NativeWindowsSerial("COM7", 115200, 1.0, kernel32=fk) as ws:
        assert ws.readline() == b"#READY,fw=2.1,records=1\r\n"
        ws.write(b"DUMP\n")
    assert fk.tx == b"DUMP\n" and fk.closed

    try:
        dwd.NativeWindowsSerial("COM7", 115200, 1.0, kernel32=FakeKernel32(err_code=5))
        raise AssertionError("Expected Access Denied RuntimeError")
    except RuntimeError as exc:
        assert "Close the Serial Monitor tab in Arduino IDE" in str(exc)


def test_live_pty_serial(daemon_bin: str) -> None:
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd, termios.TCSANOW)
    tty.setraw(master_fd, termios.TCSANOW)
    slave_name = os.ttyname(slave_fd)

    proc = subprocess.Popen(
        [daemon_bin, "--daemon"],
        stdin=master_fd,
        stdout=master_fd,
        stderr=subprocess.PIPE,
        close_fds=True,
    )
    try:
        time.sleep(0.2)
        with tempfile.TemporaryDirectory() as tmpd:
            dwd.download_from_arduino_usb(
                port=slave_name,
                baud=115200,
                out_dir=Path(tmpd),
                clear_after=True,
                set_interval=None,
                commit_test=True,
            )
            csvs = list(Path(tmpd).glob("meteo_session_*.csv"))
            assert len(csvs) == 1
            rows = csvs[0].read_text().strip().splitlines()
            assert len(rows) == 3
    finally:
        proc.terminate()
        os.close(master_fd)
        os.close(slave_fd)


if __name__ == "__main__":
    test_windows_win32_and_winreg()
    print("WIN32 CTYPES & WINREG COM7 TEST PASSED!")
    if len(sys.argv) > 1:
        test_live_pty_serial(sys.argv[1])
        print("LIVE ZERO-DEPENDENCY PTY SERIAL HANDSHAKE PASSED!")
