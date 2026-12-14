# M5StickS3: instalacja i wgranie kodu LIFT UP

Instrukcja dla MacBooka. Rób punkty po kolei. Jeśli coś pójdzie inaczej niż opisano, zatrzymaj się i wklej mi dokładny komunikat błędu (najlepiej cały tekst z dolnego okna Arduino IDE).

## 0. Czego potrzebujesz

- **M5StickS3** (naładowany albo podłączony do USB).
- Kabel **USB-A ↔ USB-C, który przesyła dane** (ten sam, który działał z XIAO). Kabel tylko do ładowania nie zadziała.
- Program **Arduino IDE 2** (ten sam co dla XIAO). Jeśli już go masz, przejdź do punktu 2.

Na Macu **nie trzeba** instalować żadnych sterowników USB ani poprawiać `python` (to było potrzebne tylko dla XIAO).

## 1. Arduino IDE

1. Wejdź na <https://www.arduino.cc/en/software> i pobierz **Arduino IDE 2** dla **macOS Intel**.
2. Otwórz plik `.dmg` i przeciągnij Arduino IDE do folderu **Aplikacje**.
3. Uruchom Arduino IDE.

## 2. Pakiet płytek M5Stack

1. **Arduino IDE → Settings** (albo Preferences).
2. W polu **Additional boards manager URLs** kliknij ikonkę okienka po prawej i w **nowej linii** dopisz:
   ```
   https://static-cdn.m5stack.com/resource/arduino/package_m5stack_index.json
   ```
   Adres Seeed (dla XIAO) może zostać w linii wyżej. Kliknij OK i jeszcze raz OK.
3. Po lewej kliknij ikonę **Boards Manager** (druga od góry, wygląda jak płytka).
4. Wyszukaj `M5Stack` i zainstaluj pakiet **M5Stack** (autor: M5Stack), wersja **3.2.5 lub nowsza**.
   Pobieranie trwa kilka minut (to kilkaset MB).

## 3. Biblioteki

Po lewej kliknij ikonę **Library Manager** (trzecia od góry, wygląda jak książki):

1. Wyszukaj `M5Unified` i zainstaluj **M5Unified** (autor: M5Stack), wersja **0.2.12 lub nowsza**.
2. Pojawi się pytanie o dodatkowe biblioteki (m.in. **M5GFX**). Kliknij **INSTALL ALL**.

Bluetooth jest już wbudowany w pakiet M5Stack. **Nie** instaluj `ArduinoBLE` do tego projektu (jest tylko dla XIAO).

## 4. Pobranie kodu

1. Pobierz ZIP z kodem (link podaję w wiadomości; po zatwierdzeniu zmian będzie to gałąź `main` → zielony przycisk **Code → Download ZIP**).
2. Rozpakuj go (dwuklik).
3. Otwórz folder `firmware/liftup-sticks3` i **kliknij dwa razy** plik `liftup-sticks3.ino`. Otworzy się w Arduino IDE.
   U góry powinny być trzy zakładki: `liftup-sticks3.ino`, `imu_fusion.h`, `rep_detector.h`.
   Nie zmieniaj nazwy folderu `liftup-sticks3`, bo Arduino wymaga, żeby nazywał się tak samo jak plik `.ino`.

## 5. Ustawienia płytki

1. Podłącz M5StickS3 kablem do Maca.
2. **Tools → Board → M5Stack → M5StickS3**.
3. **Tools → USB CDC On Boot → Enabled** (jeśli taka opcja jest na liście). Bez tego Serial Monitor nic nie pokaże.
4. **Tools → Port** i wybierz port w stylu `/dev/cu.usbmodemXXXX`.
   - Jeśli widzisz tylko `/dev/cu.Bluetooth-Incoming-Port`, przejdź do punktu 6 (tryb wgrywania).

## 6. Tryb wgrywania (gdy portu nie ma albo wgrywanie się nie udaje)

Przy pierwszym wgraniu zwykle trzeba to zrobić:

1. Urządzenie podłączone kablem.
2. **Przytrzymaj boczny przycisk zasilania ok. 2 sekundy**, aż **zielona dioda zacznie migać**. Wtedy puść.
3. W **Tools → Port** wybierz port `/dev/cu.usbmodemXXXX` (może mieć inny numer niż wcześniej).

Przyciski zasilania: 1 klik = włącz / restart, 2 szybkie kliknięcia = wyłącz.

## 7. Wgranie

1. Kliknij strzałkę **Upload** (→) u góry.
2. Pierwsza kompilacja trwa kilka minut. Postęp widać na dole (`Writing at ... (xx %)`).
3. Sukces = na końcu napis `Hard resetting via RTS pin...` (albo podobny z `Leaving...`).
4. Jeśli ekran pozostaje czarny po wgraniu w trybie z punktu 6, **kliknij raz** przycisk zasilania (restart).

Najczęstsze błędy:
- `Failed to connect to ESP32-S3` / `No serial data received` → zrób punkt 6 i spróbuj jeszcze raz.
- `M5Unified.h: No such file or directory` → nie zainstalowana biblioteka (punkt 3).
- `Sketch too big` → **Tools → Partition Scheme** i wybierz opcję z większym miejscem na aplikację (np. `8M with spiffs` albo `Huge APP`).

## 8. Test na biurku

1. Na ekranie pojawi się **menu: LIFT / JUMP / RSI**.
   - Przycisk **B** = następna pozycja, przycisk **A** = wybierz (podpowiedź jest na dole ekranu).
   - JUMP i RSI pokazują na razie „Wkrotce”.
   - Jeśli A i B działają odwrotnie niż opisane, napisz mi.
2. **Połóż urządzenie nieruchomo na stole**, wybierz **LIFT**. Pojawi się „KALIBRACJA” (ok. 1 s). Jeśli się ruszało, kalibracja powtórzy się sama.
3. Ekran LIFT:
   - duża liczba po lewej = **średnia prędkość fazy w górę** ostatniego powtórzenia (m/s), kolor: niebieski ≥ 0,8, pomarańczowy ≥ 0,4, czerwony poniżej,
   - po prawej: liczba powtórzeń (**POWT**), prędkość szczytowa (**max**), zakres ruchu (**ROM**), **spadek** prędkości względem najlepszego powtórzenia w serii (czerwony od 20 %),
   - na dole słupki powtórzeń w serii (wyższy = szybciej),
   - u góry: `BT ok` gdy telefon połączony, procent baterii.
4. Przyciski w LIFT:
   - **A** (klik) = nowa seria (licznik od zera),
   - **A przytrzymaj 1 s** = ponowna kalibracja (urządzenie musi leżeć nieruchomo),
   - **B** = powrót do menu (wyniki serii zostają).
5. Test ruchu: weź urządzenie do ręki, unieś płynnie ok. 50 cm w górę, zatrzymaj, odłóż. Po zatrzymaniu (ok. 0,2 s spokoju) powinno pojawić się powtórzenie. Trzymaj urządzenie bez obracania, na sztandze tak właśnie będzie.

### Podgląd na komputerze (opcjonalnie)

1. **Tools → Serial Monitor**, ustaw **115200 baud** i **New Line**.
2. Wejdź w tryb LIFT, w polu u góry Serial Monitora wpisz `DEBUG` i Enter. Zobaczysz 10 linii na sekundę z prędkością i częstotliwością (powinno być ok. **200 Hz**).
3. `INFO` pokazuje średnią częstotliwość, przerwy i baterię. `STOP` wyłącza podgląd. `RAW` = surowe dane do nagrywania (`tools/record_raw.py`).

### Telefon

Urządzenie jest widoczne przez Bluetooth jako **Bartek-LiftUp**, z tym samym protokołem co XIAO, więc aplikacja `vbt-tracker.html` i **nRF Connect** działają tak samo jak wcześniej. Nie możesz mieć jednocześnie włączonego XIAO i M5StickS3 (oba mają tę samą nazwę).
