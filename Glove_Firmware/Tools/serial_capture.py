#!/usr/bin/env python3
"""Minimal serial capture for any Glove_Firmware sketch.

Shows everything the ESP32 prints, saves every line to a new file in
Test Data/raw/ (append only, never edited), and sends what you type
(label + Enter) to the board.

Usage:  python3 Tools/serial_capture.py /dev/cu.usbserial-XXXX [session_name]
Quit:   Ctrl+C
Close the Arduino Serial Monitor first (only one program can hold the port).
"""
import sys, threading, datetime, pathlib, time
import serial

if len(sys.argv) < 2:
    sys.exit(__doc__)
port = sys.argv[1]
name = sys.argv[2] if len(sys.argv) > 2 else "cal_mounted"

out_dir = pathlib.Path(__file__).resolve().parent.parent / "Test Data" / "raw"
out_dir.mkdir(parents=True, exist_ok=True)
stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
out_path = out_dir / f"{stamp}_{name}.csv"

ser = serial.Serial(port, 115200, timeout=0.2)
f = open(out_path, "a", buffering=1)
f.write(f"# capture start {datetime.datetime.now().isoformat()} port={port}\n")
print(f"Saving to: {out_path}\nType a label and press Enter. Ctrl+C to quit.\n")

stop = threading.Event()

def reader():
    buf = b""
    while not stop.is_set():
        try:
            buf += ser.read(256)
        except (OSError, serial.SerialException):
            return                              # port closed on exit
        if stop.is_set():
            return
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode(errors="replace").rstrip("\r")
            f.write(text + "\n")
            if not text.startswith(("D,", "DA,", "DB,")):  # hide per-sample lines on screen
                print(text, flush=True)

threading.Thread(target=reader, daemon=True).start()
try:
    for typed in sys.stdin:
        typed = typed.strip()
        if typed:
            f.write(f"# typed {datetime.datetime.now().isoformat()} {typed}\n")
            ser.write((typed + "\n").encode())
except KeyboardInterrupt:
    pass
finally:
    stop.set()
    time.sleep(0.3)                             # let the reader finish
    f.write(f"# capture end {datetime.datetime.now().isoformat()}\n")
    f.close()
    ser.close()
    print(f"\nSaved: {out_path}")
