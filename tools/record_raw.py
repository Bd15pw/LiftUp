"""Nagrywanie surowych danych z LIFT UP do pliku CSV.

Uzycie (Serial Monitor w Arduino IDE musi byc ZAMKNIETY):
    python3 tools/record_raw.py /dev/cu.usbmodemXXXX nagranie.csv

Skrypt wlacza tryb RAW, zapisuje dane do pliku i konczy po Ctrl+C.
Wymaga biblioteki pyserial:  python3 -m pip install pyserial
"""
import sys
import time

import serial


def main():
    if len(sys.argv) != 3:
        print("Uzycie: python3 tools/record_raw.py <port> <plik.csv>")
        sys.exit(1)
    port, path = sys.argv[1], sys.argv[2]

    with serial.Serial(port, 115200, timeout=1) as ser, open(path, "w") as out:
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.write(b"RAW\n")
        print(f"Nagrywam do {path}. Zatrzymaj: Ctrl+C")
        rows = 0
        try:
            while True:
                line = ser.readline().decode(errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("#"):
                    print(line)
                    continue
                out.write(line + "\n")
                rows += 1
                if rows % 1000 == 0:
                    print(f"  {rows} probek (~{rows / 200:.0f} s)")
        except KeyboardInterrupt:
            pass
        ser.write(b"DEBUG\n")
        print(f"Zapisano {rows} probek do {path}")


if __name__ == "__main__":
    main()
