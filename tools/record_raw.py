"""Nagrywanie surowych danych z LIFT UP do pliku CSV.

Uzycie (Serial Monitor w Arduino IDE musi byc ZAMKNIETY):
    python3 tools/record_raw.py /dev/cu.usbmodemXXXX nagranie.csv
        na zywo (tryb RAW): zapisuje, az nacisniesz Ctrl+C
    python3 tools/record_raw.py /dev/cu.usbmodemXXXX nagranie.csv --dump
        pobiera nagranie z PAMIECI urzadzenia (ostatnie minuty treningu,
        firmware 4.0+). Urzadzenia nie wylaczaj przed pobraniem.

Wymaga biblioteki pyserial:  python3 -m pip install pyserial
"""
import sys
import time

import serial


def dump(port, path):
    with serial.Serial(port, 115200, timeout=5) as ser, open(path, "w") as out:
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.write(b"DUMP\n")
        print(f"Pobieram nagranie do {path}...")
        rows = 0
        started = False
        while True:
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                if not started:
                    print("Brak odpowiedzi. Czy firmware to 4.0 lub nowszy? Czy Serial Monitor jest zamkniety?")
                    return
                continue
            if line.startswith("# DUMP start"):
                started = True
                print(line)
            if not started:
                continue
            if line.startswith("# DUMP end"):
                break
            out.write(line + "\n")
            if not line.startswith("#") and not line.startswith("dt_ms"):
                rows += 1
                if rows % 20000 == 0:
                    print(f"  {rows} probek...")
        print(f"Zapisano {rows} probek (~{rows / 200:.0f} s) do {path}")


def main():
    if len(sys.argv) not in (3, 4):
        print("Uzycie: python3 tools/record_raw.py <port> <plik.csv> [--dump]")
        sys.exit(1)
    port, path = sys.argv[1], sys.argv[2]
    if len(sys.argv) == 4 and sys.argv[3] == "--dump":
        dump(port, path)
        return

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
