"""Sprawdza na komputerze, czy firmware M5StickS3 sie kompiluje (z atrapami
bibliotek z tego folderu). Arduino IDE samo dopisuje deklaracje funkcji -
ten skrypt robi to samo, potem kompiluje g++.

Uzycie (z glownego folderu projektu):  python3 tools/test/mock/check_build.py
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
INO = os.path.join(ROOT, "firmware", "liftup-sticks3", "liftup-sticks3.ino")
MOCK = os.path.dirname(os.path.abspath(__file__))

src = open(INO).read()
protos = re.findall(r"^((?:static\s+)?(?:const\s+)?[A-Za-z_][\w:]*(?:\s*\*)?\s+\**[A-Za-z_]\w*\([^;{)]*\))\s*\{",
                    src, re.M)
protos = [p for p in protos if not p.split("(")[0].split()[-1] in ("if", "for", "while", "switch")]
with tempfile.TemporaryDirectory() as d:
    main = os.path.join(d, "main.cpp")
    with open(main, "w") as f:
        f.write('#include "M5Unified.h"\nSerialMock Serial;\nM5Mock M5;\n'
                'namespace fonts { F Font2, Font4, Font7; }\n')
        # najpierw naglowki i typy z .ino (do pierwszej funkcji), potem deklaracje
        first = min(src.find(p) for p in protos)
        head, body = src[:first], src[first:]
        f.write(head)
        for p in protos:
            f.write(p + ";\n")
        f.write(body)
        f.write("\nint main() { setup(); loop(); return 0; }\n")
    cmd = ["g++", "-std=gnu++17", "-Wall", "-I", MOCK, "-I", os.path.dirname(INO), main,
           "-o", os.path.join(d, "a.out")]
    r = subprocess.run(cmd, capture_output=True, text=True)
    out = (r.stdout + r.stderr).replace(main, "liftup-sticks3.ino(+deklaracje)")
    print(out if out.strip() else "Kompilacja OK (bez ostrzezen)")
    sys.exit(r.returncode)
