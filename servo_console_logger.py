"""
servo_console_logger.py  -  type commands to servo_deadband_fsr.ino and save everything it prints

    pip install pyserial
    python servo_console_logger.py --port COM11 --name deadband_ft5330m_run1
    python servo_console_logger.py --port COM11 --baud 921600 --quiet --name controller_run1

Keys (type, then Enter):
    (empty)   pulse +2 us   (logged automatically)
    -         pulse -2 us   (logged automatically)
    e         mark the last step as "it moved here"
    560       go straight to 560 us
    f         read the FSR now
    s1        change the step size to 1 us
    # text    a NOTE saved in the log with a timestamp, not sent to the board
              (e.g.  # support removed    # +20 ml    # dropped)
    inc       INCREMENT MODE on/off (gravity tests). While on, an empty Enter is NOT
              sent to the board: it logs  "NOTE +13.2 g | water 39.6 g | load 74.9 g"
    inc 25    turn increment mode on with a 25 g step (default 13.2 g)
    jar 35.25 set the empty-object mass so the log also shows the total load
    undo      remove the last increment (pressed Enter by mistake)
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
    ap.add_argument("--inc", type=float, default=13.2, help="increment size in g for inc mode")
    ap.add_argument("--jar", type=float, default=0.0, help="empty object mass in g")
    ap.add_argument("--quiet", action="store_true",
                    help="controller: hide the 50 Hz L lines on screen, show events + a status line every 0.5 s (file still gets everything)")
    a = ap.parse_args()

    os.makedirs(a.outdir, exist_ok=True)
    path = os.path.join(a.outdir, a.name + ".csv")
    if os.path.exists(path):
        sys.exit(f"{path} already exists - choose another --name")

    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    f = open(path, "w", newline="")
    f.write("pc_time,line\n")
    stop = threading.Event()

    last_status = [0.0]

    def status_line(raw):
        # L,t_ms,state,mode,pulse_us,fsr_mv,F_N,Fref_N,v_mm_s,slip_mm,squal,W_hat
        p = raw.split(",")
        if len(p) < 12 or p[1] == "t_ms":
            return None
        try:
            return (f"   [{p[2]:<8}] mode {p[3]} | force {float(p[6]):5.2f} / target {float(p[7]):5.2f} N"
                    f" | slip {float(p[8]):6.1f} mm/s (total {float(p[9]):6.1f} mm) | pulse {float(p[4]):6.1f} | SQUAL {p[10]}"
                    + (f" | x {float(p[12]):+6.2f} y {float(p[13]):+6.2f} mm" if len(p) >= 14 else ""))
        except ValueError:
            return None                      # a garbled line - skip it on screen

    def reader():
        import time as _t
        while not stop.is_set():
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            f.write(f'{datetime.now().isoformat(timespec="milliseconds")},"{raw}"\n')
            f.flush()
            if a.quiet and raw.startswith("L,"):
                now = _t.time()
                period = 5.0 if raw.split(",")[2:3] == ["OPEN"] else 0.5   # quiet while open
                if now - last_status[0] >= period:
                    last_status[0] = now
                    sl = status_line(raw)
                    if sl:
                        print(sl)
                continue
            print("   " + raw)

    t = threading.Thread(target=reader, daemon=True)
    t.start()
    inc = {"on": False, "step": a.inc, "water": 0.0, "n": 0, "jar": a.jar}

    def note(text):
        f.write(f'{datetime.now().isoformat(timespec="milliseconds")},"NOTE {text}"\n')
        f.flush()
        print(f"   (note saved: {text})")

    def inc_text(sign):
        t = f"{sign}{inc['step']:.1f} g | water {inc['water']:.1f} g (step {inc['n']})"
        if inc["jar"] > 0:
            t += f" | load {inc['jar'] + inc['water']:.1f} g"
        return t

    print(f"Logging to {path}.  inc = increment mode, q = quit\n")
    try:
        while True:
            cmd = input()
            c = cmd.strip()
            low = c.lower()
            if low == "q":
                break
            if low.startswith("inc"):
                arg = c[3:].strip()
                if arg:
                    try:
                        inc["step"] = float(arg); inc["on"] = True
                    except ValueError:
                        print("   usage: inc   or   inc 25"); continue
                else:
                    inc["on"] = not inc["on"]
                note(f"INC MODE {'ON' if inc['on'] else 'OFF'} step {inc['step']:.1f} g, water so far {inc['water']:.1f} g")
                if inc["on"]:
                    print("   >>> increment mode: press Enter after each pour. 'undo' removes the last one, 'inc' turns it off.")
                continue
            if low.startswith("jar"):
                try:
                    inc["jar"] = float(c[3:].strip()); note(f"JAR {inc['jar']:.2f} g")
                except ValueError:
                    print("   usage: jar 35.25")
                continue
            if inc["on"] and c == "":
                inc["water"] += inc["step"]; inc["n"] += 1
                note(inc_text("+"))
                continue
            if inc["on"] and low == "undo":
                if inc["n"] > 0:
                    inc["water"] -= inc["step"]; inc["n"] -= 1
                    note("UNDO last increment -> " + inc_text(""))
                continue
            if c.startswith("#"):
                # a note for the log only (not sent to the board), e.g.  # support removed   or   # +20 ml
                note(c[1:].strip())
                continue
            f.write(f'{datetime.now().isoformat(timespec="milliseconds")},"> {c}"\n')
            ser.write((c + "\n").encode())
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
