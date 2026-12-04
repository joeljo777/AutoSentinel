"""Stress test for the airbag prototype.  Usage: python stress_test.py [PORT] [CYCLES]
Each cycle: 'c' must DEPLOY, a second 'c' must be ignored (latch), 'r' must re-arm.
"""
import csv
import re
import sys
import time

import serial  # pip install pyserial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM4"
CYCLES = int(sys.argv[2]) if len(sys.argv) > 2 else 500
DEPLOY = re.compile(r"DEPLOY latency=(\d+) us worst=\d+ us dropped=(\d+)")


def wait_for(ser, pattern, timeout, seen):
    """Return the first matching line, or None on timeout. All lines go into seen."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        line = ser.readline().decode(errors="replace").strip()
        if line:
            seen.append(line)
            if re.search(pattern, line):
                return line
    return None


def main():
    rows, latencies, dropped, faults, done = [], [], 0, 0, 0
    with serial.Serial(PORT, 115200, timeout=0.05) as ser:
        time.sleep(1)
        ser.reset_input_buffer()
        ser.write(b"r")
        if not wait_for(ser, "RE-ARMED", 2, []):
            sys.exit("No reply from board. Check the port, wiring and that it is running.")
        try:
            for i in range(1, CYCLES + 1):
                seen, errors, latency = [], [], ""

                ser.write(b"c")
                line = wait_for(ser, DEPLOY, 1, seen)
                if line:
                    m = DEPLOY.search(line)
                    latency, dropped = int(m.group(1)), int(m.group(2))
                    latencies.append(latency)
                else:
                    errors.append("no deploy")

                ser.write(b"c")
                if wait_for(ser, DEPLOY, 0.2, seen):
                    errors.append("latch failed")

                ser.write(b"r")
                if not wait_for(ser, "RE-ARMED", 1, seen):
                    errors.append("no re-arm")

                if any("FAULT" in s or "boot" in s for s in seen):
                    faults += 1
                    errors.append("fault or reset")

                done = i
                rows.append((i, "FAIL" if errors else "PASS", latency, "; ".join(errors)))
                if errors:
                    print(f"cycle {i}: {', '.join(errors)}")
                elif i % 50 == 0:
                    print(f"cycle {i}/{CYCLES} ok")
        except KeyboardInterrupt:
            print("Stopped by user")

    with open("stress_results.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cycle", "result", "latency_us", "errors"])
        w.writerows(rows)

    passed = sum(r[1] == "PASS" for r in rows)
    print(f"\nCycles: {done}  Passed: {passed}  Failed: {done - passed}")
    print(f"Fault/reset cycles: {faults}  Dropped samples: {dropped}")
    if latencies:
        print(f"Latency us: min={min(latencies)} "
              f"avg={sum(latencies) / len(latencies):.1f} max={max(latencies)}")
    print("Saved stress_results.csv")


if __name__ == "__main__":
    main()
