"""Desk Environment Monitor - computer side (MVP version).

What it does:
  * finds the Pico's USB serial port automatically
  * prints everything the Pico sends
  * saves every DATA line to a CSV file in host/logs/ (with the computer's clock time)
  * lets you type commands (help, cal, mute, thr 2000, hot 30, ...) and sends them to the Pico

Run:   python monitor.py            (auto-detect port)
       python monitor.py COM5       (choose a port)
Quit:  type  quit  or press Ctrl+C
Needs: pip install pyserial
"""

import csv
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing. Run:  python -m pip install pyserial")

PICO_USB_VENDOR_ID = 0x2E8A  # Raspberry Pi
CSV_HEADER = ["pc_time", "pico_ms", "light_avg", "temp_raw_avg", "temp_c",
              "button", "red", "green", "buzzer", "state", "problems"]


def find_pico_port():
    for port in list_ports.comports():
        if port.vid == PICO_USB_VENDOR_ID:
            return port.device
    return None


def reader(ser, csv_writer, csv_file, stop):
    """Background thread: read lines from the Pico, print them, log DATA lines."""
    while not stop.is_set():
        try:
            raw = ser.readline()  # Returns b"" after the 1 s timeout.
        except serial.SerialException:
            print("\n[!] Lost connection to the Pico (unplugged?). Type quit and restart.")
            stop.set()
            return
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        print(line)
        if line.startswith("DATA,"):
            fields = line.split(",")[1:]
            if len(fields) == len(CSV_HEADER) - 1:  # Ignore damaged lines.
                csv_writer.writerow([datetime.now().isoformat(timespec="milliseconds")] + fields)
                csv_file.flush()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_pico_port()
    if port is None:
        sys.exit("No Pico found. Is it plugged in and running desk_monitor.uf2? "
                 "Close the VS Code Serial Monitor first (only one program can open the port).")

    log_dir = Path(__file__).parent / "logs"
    log_dir.mkdir(exist_ok=True)
    log_path = log_dir / f"log_{datetime.now():%Y%m%d_%H%M%S}.csv"

    ser = serial.Serial(port, 115200, timeout=1)
    print(f"Connected to {port}. Logging to {log_path}")
    print("Type a command and press Enter (help, status, cal, mute, thr 2000, hot 30, quit).")

    stop = threading.Event()
    with open(log_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)
        t = threading.Thread(target=reader, args=(ser, writer, f, stop), daemon=True)
        t.start()
        try:
            while not stop.is_set():
                cmd = input()
                if cmd.strip().lower() in ("quit", "exit"):
                    break
                ser.write((cmd + "\n").encode())
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            stop.set()
            time.sleep(0.2)
            ser.close()
    print(f"Saved {log_path}")


if __name__ == "__main__":
    main()
