"""rig_logger.py - save everything the ESP32 prints to a file while you type commands.

Usage:   python rig_logger.py COM5 servo_runs/fsr_cell_run1.txt
Needs:   pip install pyserial
Type commands (o, t, c 700, s, h 120 ...) and press Enter. Ctrl+C to quit.
Afterwards: lines starting with L, STEP, HOLD are CSV rows (see the sketch header for columns).
"""
import sys
import threading
import time

import serial

if len(sys.argv) < 3:
    sys.exit("usage: python rig_logger.py <port> <output_file>")

port, out_path = sys.argv[1], sys.argv[2]
ser = serial.Serial(port, 115200, timeout=0.2)
time.sleep(0.3)
stop = False


def reader(f):
    while not stop:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").rstrip()
        f.write(f"{time.time():.3f},{line}\n")
        f.flush()
        if not line.startswith("L,"):          # keep the screen readable; L lines go to the file
            print(line)


with open(out_path, "a", encoding="utf-8") as f:
    f.write(f"# started {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
    t = threading.Thread(target=reader, args=(f,), daemon=True)
    t.start()
    try:
        while True:
            cmd = input()
            f.write(f"{time.time():.3f},>> {cmd}\n")
            ser.write((cmd + "\n").encode())
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop = True
        time.sleep(0.3)
        ser.close()
        print(f"\nSaved to {out_path}")
