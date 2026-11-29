# Instalacja od zera i test firmware (krok 1)

Instrukcja dla MacBooka po formatowaniu. Rób punkty po kolei. Jeśli coś pójdzie inaczej niż opisano, zatrzymaj się i wklej mi dokładny komunikat błędu.

## 0. Czego potrzebujesz

- Płytka **Seeed XIAO nRF52840 Sense**.
- Kabel **USB-A ↔ USB-C, który przesyła dane**. Kabel tylko do ładowania nie zadziała: płytka będzie świecić, ale komputer jej nie zobaczy.

## 1. Arduino IDE

1. Wejdź na <https://www.arduino.cc/en/software> i pobierz **Arduino IDE 2** dla **macOS Intel** (MacBook Air 2013 ma procesor Intel).
2. Otwórz pobrany plik `.dmg` i przeciągnij Arduino IDE do folderu **Aplikacje**.
3. Uruchom Arduino IDE. Jeśli macOS zapyta, czy otworzyć aplikację pobraną z internetu, kliknij **Otwórz**.

Jeśli Arduino IDE 2 nie chce się uruchomić na Twojej wersji macOS, na tej samej stronie niżej jest **Legacy IDE 1.8.19**. Działa tak samo.

## 2. Pakiet płytki

1. **Arduino IDE → Settings** (albo Preferences).
2. W polu **Additional boards manager URLs** wklej:
   ```
   https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
   ```
   i kliknij OK.
3. Po lewej kliknij ikonę **Boards Manager** (druga od góry) i wyszukaj `Seeed nRF52 mbed`.
4. Zainstaluj **Seeed nRF52 mbed-enabled Boards**.
   **Nie** instaluj „Seeed nRF52 Boards” bez słowa *mbed*, bo nie współpracuje z biblioteką Bluetooth.

## 3. Biblioteki

Po lewej kliknij ikonę **Library Manager** (trzecia od góry) i zainstaluj:

1. **Seeed Arduino LSM6DS3** (autor: Seeed Studio). Nie pomyl jej z `Arduino_LSM6DS3`.
2. **ArduinoBLE** (autor: Arduino).

## 4. Naprawa „python” (macOS)

Przy wgrywaniu kodu na tę płytkę Arduino szuka programu `python`, którego macOS nie ma. Robimy to raz. Otwórz **Terminal** (Cmd+Spacja, wpisz „Terminal”) i wpisuj **po jednej komendzie**.

1. Narzędzia Apple (po formatowaniu ich nie ma):
   ```
   xcode-select --install
   ```
   Pojawi się okno, kliknij **Zainstaluj** i poczekaj kilka minut. Jeśli zobaczysz „already installed”, to też dobrze.
2. Folder na link:
   ```
   sudo mkdir -p /usr/local/bin
   ```
   Jeśli pojawi się `Password:`, wpisz hasło do Maca (litery nie będą widoczne, to normalne) i Enter. **Hasło wpisuj tylko wtedy, gdy widzisz `Password:`.**
3. Link `python`:
   ```
   sudo ln -sf /Library/Developer/CommandLineTools/usr/bin/python3 /usr/local/bin/python
   ```
4. Sprawdzenie:
   ```
   python --version
   ```
   Powinno pokazać coś w stylu `Python 3.9.6`.

## 5. Pobranie kodu

1. Pobierz ZIP z kodem (link podaję w wiadomości, po zatwierdzeniu zmian będzie to po prostu gałąź `main` → zielony przycisk **Code → Download ZIP**).
2. Rozpakuj go (dwuklik).
3. W Arduino IDE: **File → Open** i wybierz plik `firmware/liftup-firmware/liftup-firmware.ino`.
   U góry powinny być dwie zakładki: `liftup-firmware.ino` i `imu_fusion.h`. Nie zmieniaj nazwy folderu `liftup-firmware`, bo Arduino wymaga, żeby nazywał się tak samo jak plik `.ino`.

## 6. Wgranie na płytkę

1. Podłącz płytkę kablem.
2. **Tools → Board → Seeed nRF52 mbed-enabled Boards → Seeed XIAO nRF52840 Sense**.
3. **Tools → Port** i wybierz port w stylu `/dev/cu.usbmodemXXXX`.
   - Jeśli widzisz tylko `/dev/cu.Bluetooth-Incoming-Port`, komputer nie widzi płytki. Spróbuj innego kabla albo **dwa razy szybko kliknij** malutki przycisk RESET na płytce i sprawdź listę jeszcze raz.
4. Kliknij strzałkę **Upload** (→).
   Pierwsza kompilacja trwa kilka minut. Sukces = na dole napis `Device programmed.`

## 7. Test na biurku

1. **Tools → Serial Monitor**. Na dole okna ustaw **115200 baud** oraz **New Line**.
2. Połóż płytkę nieruchomo i kliknij raz RESET (pojedynczo). Powinieneś zobaczyć:
   ```
   LIFT UP firmware 2.0-krok1
   BLE uruchomione. ...
   Kalibracja: poloz plytke nieruchomo ...
   Kalibracja OK. Grawitacja: 1.0xxx g, bias zyro [dps]: ...
   ```
   a potem 10 linii na sekundę:
   ```
   przechyl:   2.1 st | a_pion: +0.001 g | v: +0.00 m/s | max v: +0.00 | bezruch: TAK | 200 Hz
   ```

Sprawdź po kolei i zanotuj, co widzisz:

| Test | Co zrobić | Czego się spodziewam |
| --- | --- | --- |
| A. Bezruch | Płytka leży | `bezruch: TAK`, zielona dioda świeci, `v: +0.00`, `a_pion` blisko 0 (±0.01), ok. 200 Hz |
| B. Przechył | Powoli przechyl płytkę na bok (ok. 90°) i połóż | `przechyl` rośnie do ok. 90, `a_pion` zostaje blisko 0, po odłożeniu `v` wraca do 0 |
| C. Ruch w górę | Podnieś płytkę szybko o ok. 50 cm i zatrzymaj | `max v` dodatnie (np. +1 do +2 m/s) |
| D. Ruch w dół | Opuść płytkę o ok. 50 cm i zatrzymaj | `max v` ujemne |
| E. Do góry nogami | Odwróć płytkę, kliknij RESET | Kalibracja przechodzi, test A działa tak samo |
| F. Tryb RAW | Wpisz `RAW` w polu u góry Serial Monitora i Enter | Szybko lecące linie z liczbami po przecinku. Wpisz `DEBUG`, żeby wrócić |

**Co mi odesłać:** po kilka linii z testów A, B i C (zaznacz i skopiuj z Serial Monitora) oraz informację, czy coś wyglądało inaczej niż w tabeli.

## 8. Nagrywanie do pliku (opcjonalnie, na później)

Do nagrywania ruchu do pliku CSV służy skrypt `tools/record_raw.py`.

1. Zamknij Serial Monitor w Arduino IDE (port może mieć otwarty tylko jeden program).
2. W Terminalu, raz:
   ```
   python3 -m pip install --user pyserial
   ```
3. Przejdź do rozpakowanego folderu projektu (przeciągnij folder do okna Terminala po wpisaniu `cd `):
   ```
   cd <przeciągnij tu folder>
   ```
4. Nagrywanie (zamień `XXXX` na numer portu z Arduino IDE):
   ```
   python3 tools/record_raw.py /dev/cu.usbmodemXXXX test1.csv
   ```
   Zatrzymujesz klawiszami **Ctrl+C**.
