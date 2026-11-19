"""
servo_console_logger.py  -  type commands to servo_deadband_fsr.ino and save everything it prints

    pip install pyserial
    python servo_console_logger.py --port COM11 --name deadband_ft5330m_run1

Keys (type, then Enter):
    (empty)   pulse +2 us   (logged automatically)
    -         pulse -2 us   (logged automatically)
    e         mark the last step as "it moved here"
    560       go straight to 560 us
    f         read the FSR now
    s1        change the step size to 1 us
    q         quit and save

Everything the board prints is saved, with a PC timestamp, to
    servo_runs/<name>.csv
Close the Arduino Serial Monitor first: only one program can use the COM port.
"""
import argparse
import os
import sys
import threading
from datetime import datetime

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--name", required=True)
    ap.add_argument("--outdir", default="servo_runs")
    a = ap.parse_args()

    os.makedirs(a.outdir, exist_ok=True)
    path = os.path.join(a.outdir, a.name + ".csv")
    if os.path.exists(path):
        sys.exit(f"{path} already exists - choose another --name")

    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    f = open(path, "w", newline="")
    f.write("pc_time,line\n")
    stop = threading.Event()

    def reader():
        while not stop.is_set():
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            f.write(f'{datetime.now().isoformat(timespec="milliseconds")},"{raw}"\n')
            f.flush()
            print("   " + raw)

    t = threading.Thread(target=reader, daemon=True)
    t.start()
    print(f"Logging to {path}.  Enter = +step, '-' = -step, e = mark, q = quit\n")
    try:
        while True:
            cmd = input()
            if cmd.strip().lower() == "q":
                break
            f.write(f'{datetime.now().isoformat(timespec="milliseconds")},"> {cmd.strip()}"\n')
            ser.write((cmd.strip() + "\n").encode())
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop.set()
        t.join(timeout=1)
        f.close()
        ser.close()
        print(f"Saved to {path}")


if __name__ == "__main__":
    main()
