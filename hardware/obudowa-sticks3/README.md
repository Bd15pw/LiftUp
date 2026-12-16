# Obudowa (uchwyt) na M5StickS3 — LIFT UP

Uchwyt zostaje na sztandze (albo na kostce), a sam M5StickS3 wkłada się i wyjmuje — trzymają go 4 magnesy neodymowe w dnie i 4 narożniki.

![Na gryfie](wyniki/podglad_na_gryfie.png)
![Obie wersje](wyniki/podglad_obie_wersje.png)

## Pliki
| Plik | Co to |
|---|---|
| `wyniki/liftup_sticks3_sztanga.stl` | wersja na gryf olimpijski (wgłębienie Ø29 mm, pasuje na 28 mm i 25 mm) |
| `wyniki/liftup_sticks3_kostka.stl` | wersja na kostkę/łydkę (łagodne wygięcie R40) |
| `wyniki/*.blend` | te same modele do otwarcia w Blenderze |
| `obudowa_sticks3.py` | skrypt Blendera, który generuje modele — zmiana wymiarów = zmiana liczby u góry pliku |

## Wymiary
- M5StickS3 wg [oficjalnej dokumentacji](https://docs.m5stack.com/en/core/StickS3): **48,0 × 24,0 × 15,0 mm, 20 g** (zgadza się z pomiarem 24 × 48).
- Kieszeń: 48,6 × 24,6 mm (luz 0,3 mm na stronę).
- Uchwyt: 53,4 × 29,4 mm, wysokość 19,1 mm (sztanga) / 16,4 mm (kostka). Ze stickiem ok. 28 mm nad gryfem.
- Tunel na pasek rzepowy: 23 × 3,5 mm, w poprzek uchwytu (pasek 20 mm przechodzi pod dnem i owija gryf/nogę).
- Gniazda na magnesy: 4 × Ø8,3 × 3,1 mm → magnesy **8 × 3 mm** (np. N52).
- Boki są otwarte (zostają tylko narożniki "L" 6 mm wysokości), więc ekran, przyciski, USB-C, Grove i Hat2 są dostępne.

## Magnesy — WAŻNE
StickS3 ma magnes w tylnej ściance. Magnes przyciąga magnes tylko przy dobrej biegunowości:
1. Przyłóż każdy magnes do pleców sticka. Strona, która **przyciąga**, ma być **u góry** w gnieździe.
2. Zaznacz ją flamastrem, dopiero potem wklej (kropla kleju cyjanoakrylowego / "kropelki" albo epoksydu).
3. Jeśli magnes sticka okaże się słaby albo kłopotliwy, zamiast magnesów wklej stalowe podkładki 8 mm — magnes sticka przyciągnie je zawsze, bez pilnowania biegunów.

## Druk
- Materiał: **PETG** (wytrzymalszy na upadki niż PLA). Wersja na kostkę może być też z TPU (miększa dla nogi, ale magnesy wtedy wklejać epoksydem).
- Warstwa 0,2 mm, ścianki 3–4 obrysy, wypełnienie 30–40 %.
- **Ustawienie bez podpór:** postaw uchwyt na krótszym końcu (pionowo, 53 mm wysokości) + brim 5 mm. Wtedy wgłębienie i tunel drukują się bez podpór.
- Alternatywa: płasko wgłębieniem do stołu z podporami "tylko od stołu" (support on build plate only) — podpory pod wgłębieniem trzeba będzie potem wyłamać.
- Po wydruku sprawdź, czy stick wchodzi. Za ciasno → w skrypcie `LUZ = 0.4`; za luźno → `LUZ = 0.2`.

## Zmiana wymiarów
```
pip install bpy        # albo użyj zainstalowanego Blendera
python3 obudowa_sticks3.py
# lub: blender --background --python obudowa_sticks3.py
```
