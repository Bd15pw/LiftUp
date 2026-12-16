# Obudowa (uchwyt) na M5StickS3 — LIFT UP

Uchwyt zostaje na sztandze, na kostce albo na pasku spodni, a sam M5StickS3 wkłada się i wyjmuje — trzyma go magnes w dnie (naprzeciw magnesu sticka) i 4 narożniki.

| Na gryfie | Na kostce | Klips na pasek |
|---|---|---|
| ![](wyniki/podglad_gryf.png) | ![](wyniki/podglad_kostka.png) | ![](wyniki/podglad_klips.png) |

![Gniazdo magnesu](wyniki/podglad_magnes.png)

## Pliki
| Plik | Co to |
|---|---|
| `wyniki/liftup_sticks3_sztanga.stl` | na gryf olimpijski (wgłębienie Ø29 mm, pasuje na 28 mm i 25 mm) + tunel na pasek rzepowy |
| `wyniki/liftup_sticks3_kostka.stl` | na kostkę/łydkę (płaski spód) + tunel na pasek rzepowy |
| `wyniki/liftup_sticks3_klips.stl` | z klipsem do wsunięcia za pasek spodni (szczelina 4 mm z zaczepem) |
| `wyniki/*.blend` | te same modele do otwarcia w Blenderze |
| `obudowa_sticks3.py` | skrypt Blendera, który generuje modele — zmiana wymiarów = zmiana liczby u góry pliku |

## Wymiary
- M5StickS3 wg [oficjalnej dokumentacji](https://docs.m5stack.com/en/core/StickS3): **48,0 × 24,0 × 15,0 mm, 20 g** (zgadza się z pomiarem 24 × 48).
- Kieszeń: 48,6 × 24,6 mm (luz 0,3 mm na stronę).
- Uchwyt: 53,4 × 29,4 mm; wysokość 20,4 mm (sztanga) / 14,9 mm (kostka) / 16,2 mm (klips).
- Tunel na pasek rzepowy: 23 × 3,5 mm, w poprzek uchwytu (pasek 20 mm przechodzi pod dnem i owija gryf/nogę).
- Klips: język 2,4 mm, szczelina 4 mm, przy wejściu garb zaczepu (zwęża do ok. 2,4 mm), skos ułatwiający wsunięcie paska.
- Boki są otwarte (zostają tylko narożniki "L" 6 mm wysokości), więc ekran, przyciski, USB-C, Grove i Hat2 są dostępne.

## Magnes — WAŻNE
**Gdzie jest magnes sticka:** w oficjalnym modelu 3D M5Stack (`M5_Hardware/Products/K150_StickS3/Structures/StickS3.stl`) tylna ścianka ma jeden okrągły otwór **Ø12 mm dokładnie na środku** (12 mm od boku, 24 mm od końca). To miejsce na magnes ("magnetic back"). Dlatego w uchwycie jest **jedno gniazdo Ø13,3 × 3,1 mm na środku dna (pod magnes 13 × 3 mm)**, dokładnie naprzeciw. Uchwyt jest symetryczny, więc stick można wkładać w obie strony.

Szybki test na żywo: przesuń spinacz biurowy po plecach sticka — najmocniej powinien "kleić się" na środku.

Do gniazda pasuje:
- **magnes neodymowy walcowy 13 × 3 mm (np. N38)** — mocniejszy, ale trzeba pilnować biegunów: przyłóż magnes do pleców sticka, strona, która **przyciąga**, idzie **do góry**; zaznacz ją flamastrem przed wklejeniem,
- albo **stalowy krążek / podkładka 12–13 mm** (grubość do 3 mm) — magnes sticka przyciągnie go zawsze, bez pilnowania biegunów.

Klej: cyjanoakryl ("kropelka") albo epoksyd.

## Druk
- Materiał: **PETG** (wytrzymalszy na upadki niż PLA, a klips w PETG sprężynuje i nie pęka tak łatwo). Wersja na kostkę może być też z TPU (miększa dla nogi, magnes wtedy wkleić epoksydem). Klipsa nie drukuj z PLA — pęknie.
- Warstwa 0,2 mm, ścianki 3–4 obrysy, wypełnienie 30–40 %.
- **Kostka:** płaskim spodem do stołu, bez podpór (tunel 23 mm drukarka przemostkuje).
- **Sztanga — ustawienie bez podpór:** postaw uchwyt na krótszym końcu (pionowo, 53 mm wysokości) + brim 5 mm. Wtedy wgłębienie i tunel drukują się bez podpór.
- **Klips:** połóż na dłuższym boku (bokiem do stołu, 29 mm wysokości) + brim. Warstwy idą wtedy wzdłuż zgięcia klipsa, więc nie pęknie przy odginaniu.
- Alternatywa: płasko wgłębieniem do stołu z podporami "tylko od stołu" (support on build plate only) — podpory pod wgłębieniem trzeba będzie potem wyłamać.
- Po wydruku sprawdź, czy stick wchodzi. Za ciasno → w skrypcie `LUZ = 0.4`; za luźno → `LUZ = 0.2`.

## Zmiana wymiarów
```
pip install bpy        # albo użyj zainstalowanego Blendera
python3 obudowa_sticks3.py
# lub: blender --background --python obudowa_sticks3.py
```
