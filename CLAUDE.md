# Bartek-LiftUp — projekt VBT (pomiar prędkości sztangi)

> Plik kontekstowy do kontynuacji projektu w Claude Code. Zawiera cel, sprzęt, stan prac, instrukcje krok po kroku, wnioski z błędów i plan dalszych prac.
> Język komunikacji z użytkownikiem: **polski**. Użytkownik jest początkujący (podstawy Arduino, Python, JavaScript) — tłumacz prosto, krok po kroku, jedna komenda na raz.

## 1. Cel projektu

Małe urządzenie (wielkość pudełka zapałek) przyczepiane **magnesami** do sztangi, które:
- mierzy prędkość sztangi w ćwiczeniach: zarzut, wyciskanie na ławce płaskiej, przysiad ze sztangą na plecach,
- liczy powtórzenia (dół-góra-dół = 1 powtórzenie),
- podaje czas ruchu i prędkość szczytową każdego powtórzenia (do oceny mocy i narastającego zmęczenia),
- wysyła dane przez **Bluetooth (BLE)** na telefon, gdzie aplikacja pokazuje je na żywo.

Etapy: (1) działający koncept na USB → (2) BLE → (3) aplikacja webowa jako proof of concept na siłownię → (4) bateria + usypianie + obudowa 3D → (5) docelowo natywna aplikacja (React Native).

## 2. Sprzęt

> **Od 2026-12-14 główne urządzenie: M5StickS3** (ESP32-S3, IMU BMI270, ekran 135×240, przyciski KEY1=A (G11), KEY2=B (G12), bateria 250 mAh, PMIC M5PM1). Firmware: `firmware/liftup-sticks3/`, instrukcja: `docs/INSTALACJA-STICKS3.md`. Menu na ekranie: LIFT (działa) / JUMP (wysokość skoku z czasu lotu, urządzenie na kostce/sznurowadłach, `jump_detector.h`, BLE `JUMP:n,H:cm,T:ms`) / RSI (na razie „Wkrotce”). Wgrywanie na Macu Bartka działa tylko z trybu download (przytrzymać zasilanie ~2 s do migania zielonej diody), potem 1 klik zasilania. Aplikacja na telefon: `app/vbt-tracker.html` (zakładki LIFT/JUMP, przełączane komunikatem `MODE:` z urządzenia), hosting GitHub Pages `https://bd15pw.github.io/LiftUp/` (Pages włącza użytkownik w Settings → Pages; proxy sesji nie pozwala na API Pages). Ten sam protokół BLE co XIAO. Od 3.3: start serii po `holdS` s spokoju (domyślnie 4 s, `HOLD:n`) z pikiem i `SET:GO`; tryb `START:GORA` (powtórzenie wymaga najpierw zejścia ≥ minRom, więc zdjęcie ze stojaka się nie liczy) / `START:DOL`; tempo (faza w dół, pauza, faza w górę) w paczce binarnej 16 B (ALGO_VERSION 3); test gotowości 3×CMJ liczony w aplikacji (IndexedDB, typ `readiness`). Kalibracja raz na trening, nie per seria. Opis XIAO poniżej zostaje jako historia.

> **Wersja 4.0-sticks3 (2026-12-18, po pierwszym teście na siłowni, ALGO_VERSION 4):** (1) LIFT: koniec odcinka ruchu („postój”) tylko gdy pionowe przyspieszenie ≈ 0 **i** policzona prędkość ≈ 0 (wolny równy ruch nie jest już bezruchem; w 3.3 część wolnego ruchu ginęła → prędkości złe i podobne); prędkość „w tle” poza odcinkiem łapie bardzo wolny start ruchu; odcinek kończy się też w górnym punkcie powtórzenia (wynik na żywo ~0,1–0,2 s po górze, było 5–11 s po serii); błąd pionu douczany z korekty dryfu. Cały tor LIFT w `lift_pipeline.h` (ten sam kod na urządzeniu i PC). (2) JUMP: na **pasie** wysokość z prędkości odbicia (v²/2g, pion z żyroskopu od 1–2 s spokojnego stania), na **kostce** z czasu lotu z lepszym potwierdzaniem lądowania (było ~20 cm zamiast więcej); przełącznik B 1 s / komendy `PAS`/`KOSTKA`; BLE dodatkowo `JX:L<cm>,O<cm>` i `PLACE:`. Test gotowości porównuje tylko testy tą samą metodą i `algo>=4`. (3) Nagrywanie surowych danych w RAM/PSRAM (`raw_recorder.h`), komenda `DUMP`, pobieranie `tools/record_raw.py <port> plik.csv --dump`, odtwarzanie `tools/test/replay.cpp`. Testy na PC: `test_lift_sim.cpp` (tor 3D z błędami czujnika), `test_jump_takeoff.cpp`, sprawdzenie kompilacji firmware z atrapami: `python3 tools/test/mock/check_build.py`. Wszystko sprawdzone tylko na symulacji — do potwierdzenia nagraniem z siłowni.

- **Seeed XIAO nRF52840 Sense** (wbudowany IMU LSM6DS3TR-C: akcelerometr + żyroskop, adres I2C 0x6A). Nic dodatkowego nie trzeba dokupować do pomiaru.
- Komputer: **MacBook Air 2013** (porty USB-A) → potrzebny kabel **USB-A ↔ USB-C przesyłający dane** (kabel tylko do ładowania nie zadziała).
- Telefon: Android (Chrome) do testów BLE i aplikacji webowej. Web Bluetooth **nie działa na iPhonie**.
- Bateria (jeszcze niezamówiona/niepodłączona): **LiPo 3.7V**, dobór 150–500 mAh pod rozmiar obudowy (rozważane 400 mAh, płaskie ogniwo ok. 20–25 × 35–40 × 5–6 mm). Ogniwo musi mieć wbudowaną ochronę.
- **Płytka użytkownika NIE ma gniazda JST** — na spodzie są gołe pady oznaczone `+` i `BAT` / `-`. Baterię trzeba **przylutować** (bezpośrednio albo przez własne złącze JST 1.25 mm na przewodach, jeśli ma być odłączalna). Zawsze podwójnie sprawdzić polaryzację przed lutowaniem. Płytka ma wbudowaną ładowarkę — ładuje się przez USB-C.
- Do zakupu/przygotowania: lutownica + cyna, koszulka termokurczliwa lub taśma kaptonowa, magnesy neodymowe (dobrać siłę po zważeniu gotowego urządzenia), PETG (korpus) i opcjonalnie TPU (zderzak/bumper).

## 3. Środowisko i konfiguracja (Arduino IDE na macOS)

### 3.1 Płytka — WAŻNE
- Pakiet **"Seeed nRF52 mbed-enabled Boards"** (Boards Manager → szukaj `Seeed nRF52 mbed`) i płytka **Seeed XIAO nRF52840 Sense** z tej grupy.
- Zwykły pakiet "Seeed nRF52 Boards" (Bluefruit/Adafruit) **nie współpracuje z ArduinoBLE** → błąd linkowania `undefined reference to 'HCITransport'`.
- Additional Boards Manager URL: `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`

### 3.2 Biblioteki
- **Seeed Arduino LSM6DS3** (autor Seeed Studio) — nagłówek `LSM6DS3.h`. Jeśli `fatal error: LSM6DS3.h: No such file`, zainstalowana jest zła biblioteka (np. `Arduino_LSM6DS3` dla Nano 33 BLE) — odinstalować i zainstalować tę właściwą.
- **ArduinoBLE** (autor Arduino).

### 3.3 Wgrywanie kodu
- Port: `Tools → Port` → `/dev/cu.usbmodemXXXX`. Port `/dev/cu.Bluetooth-Incoming-Port` to zły port (wirtualny Bluetooth macOS) — jeśli tylko on jest na liście, płytka nie jest widoczna (zły kabel / brak transferu danych).
- Tryb bootloadera: **dwukrotne szybkie kliknięcie RESET** (double-tap). Pojedyncze kliknięcie RESET = zwykły restart programu (zeruje licznik i robi kalibrację od nowa).
- Cykliczna zmiana kolorów diody RGB (zielony/czerwony/niebieski) to prawdopodobnie fabryczny program demo, nie wskaźnik DFU — liczy się, czy pojawił się nowy port.
- Serial Monitor: **115200** baud.
- Sukces wgrania: log kończy się `Device programmed.`

### 3.4 Naprawa `python` na macOS (historia problemu)
Błąd przy wgrywaniu: `exec: "python": executable file not found in $PATH`. Na macOS jest tylko `python3`; `/usr/bin/python3` to stub Apple, który nie działa po podlinkowaniu pod nazwą `python`. Rozwiązanie, które zadziałało:
```
sudo mkdir -p /usr/local/bin
sudo rm /usr/local/bin/python            # jeśli istnieje stary, błędny link
sudo ln -s /Library/Developer/CommandLineTools/usr/bin/python3 /usr/local/bin/python
hash -r
python --version                          # → Python 3.9.6
```
Uwaga bezpieczeństwa: podczas tej sesji użytkownik wpisał hasło do macOS jawnie w terminalu (`sudo` nie poprosił o hasło). Zalecono zmianę hasła konta. Wpisywać hasło tylko wtedy, gdy `sudo` wyświetli `Password:`.

## 4. Jak działa pomiar (algorytm)

> **Plan v2 (zatwierdzony 2026-11-29):** projekt techniczny https://claude.ai/artifact/U8dYbq4zDECanUh23v7nXk. Krok 1 (fuzja, 200 Hz, RAW) jest w kodzie. Krok 2: odcinki ruchu od bezruchu do bezruchu, liniowa korekta dryfu, średnia/szczytowa prędkość fazy w górę, zakres ruchu, binarny protokół BLE. Opis poniżej dotyczy **starej wersji 1** i stary licznik miał błąd: raportował prędkość fazy w dół (przysiad/ławka) zamiast fazy w górę.

1. **Kalibracja** (płytka nieruchomo, w docelowej orientacji, ~1 s / 200 próbek): uśrednienie wektora grawitacji (`gravX/Y/Z`) i wybór **osi dominującej** (największa |wartość|) jako osi pionowej ruchu. Znak osi ustalany względem grawitacji, żeby "w górę" było dodatnie.
2. **Przyspieszenie** = odczyt − grawitacja skalibrowana. Do całkowania używane jest **przyspieszenie ze znakiem tylko na osi dominującej** (rotację i pozostałe osie ignorujemy — sztanga w tych ćwiczeniach porusza się głównie góra-dół; płytka jest przyczepiona do gryfu i nie obraca się znacząco).
3. **Prędkość** = całkowanie przyspieszenia (`v += a·9.81·dt`).
4. **ZUPT (Zero Velocity Update)**: gdy magnituda przyspieszenia (wszystkie osie) < `STILL_THRESHOLD`, prędkość jest zerowana. Bez tego prędkość "ucieka" (dryf całkowania). Algorytm celowo **nie śledzi pozycji** (podwójne całkowanie z tanim MEMS-em dryfuje błyskawicznie) — liczy prędkość i kierunek, więc sztanga nie musi wracać w dokładnie to samo miejsce.
5. **Maszyna stanów powtórzeń**: `SPOCZYNEK → RUCH_A/RUCH_B` (prędkość przekracza `MOVE_THRESHOLD` w którąś stronę) → zmiana znaku prędkości → powrót do bezruchu = **powtórzenie zaliczone**, o ile spełnia debounce.
6. **Debounce**: czas trwania ≥ `MIN_REP_DURATION` oraz szczytowa prędkość ≥ `MIN_PEAK_VELOCITY`; inaczej "zignorowano zbyt krótki/słaby ruch".

### Progi (aktualne wartości, do dostrojenia na prawdziwej sztandze)
| Stała | Wartość | Znaczenie |
|---|---|---|
| `STILL_THRESHOLD` | 0.04 g | próg bezruchu (magnituda); ↑ = większa tolerancja drgań, ale ryzyko przedwczesnego zakończenia wolnego ruchu |
| `MOVE_THRESHOLD` | 0.05 m/s | próg startu ruchu; ↑ = ignoruje wolniejsze ruchy |
| `MIN_REP_DURATION` | 400 ms | min. czas powtórzenia; skuteczniejszy w odfiltrowaniu fałszywych niż dwa powyższe |
| `MIN_PEAK_VELOCITY` | 0.15 m/s | min. prędkość szczytowa; typowe prędkości sztangi to 0.2–1.5 m/s |

Zmieniać progi małymi krokami (np. +0.01), najpierw `MIN_PEAK_VELOCITY`/`MIN_REP_DURATION`. Dotychczasowe testy były **ręką w powietrzu**, nie na sztandze — wartości mogą wymagać korekty. Zarzut: sztanga bywa zrzucana — uwzględnić w teście i wytrzymałości obudowy.

Testy w ręku: dryf pojawiał się, gdy płytka była nawet lekko obracana (zmienia się rzut grawitacji między osiami) — to artefakt testowania w ręku, nie realnego użycia na sztandze.

## 5. Protokół BLE

- Nazwa urządzenia: **`Bartek-LiftUp`** (`BLE.setLocalName`)
- Service UUID: `19B10000-E8F2-537E-4F6C-D104768A1214`
- `19B10001-...` — **dane** (Read + Notify, 40 B tekstu). Wysyła:
  - `REP:<nr>,V:<prędkość szczytowa m/s>,T:<czas ms>` po każdym powtórzeniu, np. `REP:3,V:-0.45,T:620` (znak V zależy od kierunku ruchu; aplikacja używa wartości bezwzględnej)
  - `READY`, `CALIBRATING`, `RESET_OK` jako komunikaty stanu
- `19B10002-...` — **sterowanie** (Write, 20 B). Komenda `RESET`: zeruje licznik, prędkość i stan, wysyła `CALIBRATING`, robi **nową kalibrację** (~1 s, płytka musi być nieruchoma — wysyłać, gdy sztanga stoi na stojaku), wysyła `READY`. Miejsce na kolejne komendy (np. `RECALIBRATE`).
- Test bez własnej aplikacji: **nRF Connect for Mobile** → Scan → `Bartek-LiftUp` → Connect → rozwiń serwis `19B10000` → włącz Notify przy `19B10001`; do testu resetu zapisz tekst `RESET` w `19B10002`. (Opcje przy łączeniu: wystarczy zwykłe Connect / autoconnect; Bond niepotrzebny.)
- Jeśli telefon nie widzi urządzenia: sprawdzić w Serial Monitorze komunikat startu BLE; na Androidzie skanowanie BLE często wymaga włączonej lokalizacji; sprawdzić filtry w nRF Connect.

## 6. Pliki projektu

| Plik | Opis |
|---|---|
| `firmware/liftup-firmware/liftup-firmware.ino` | Firmware. Od wersji 2.0-krok1: 200 Hz, fuzja czujników (Mahony), wykrywanie bezruchu, tryby DEBUG/RAW/STOP, komenda CAL. **Licznik powtórzeń tymczasowo usunięty** (wraca w kroku 2). |
| `firmware/liftup-sticks3/liftup-sticks3.ino` | Firmware M5StickS3 (3.0-sticks3): menu LIFT/JUMP/RSI, licznik powtórzeń z kroku 2 (kopie `imu_fusion.h`, `rep_detector.h`), ekran, BLE (biblioteka BLE z pakietu ESP32), BMI270 ustawiony na 200 Hz. |
| `firmware/liftup-firmware/imu_fusion.h` | Filtr Mahony + detektor bezruchu, czysty C++ (kompiluje się też na PC). |
| `tools/test/test_fusion.cpp` | Testy fuzji na PC: `g++ -I firmware/liftup-firmware tools/test/test_fusion.cpp -o /tmp/t && /tmp/t`. |
| `tools/test/test_reps.cpp` | Test licznika LIFT (start serii po spokoju, zdjęcie ze stojaka, tempo): `g++ -I firmware/liftup-sticks3 tools/test/test_reps.cpp -o /tmp/tr && /tmp/tr`. |
| `tools/test/test_jump.cpp` | Test wykrywania skoków na symulacji: `g++ -I firmware/liftup-sticks3 tools/test/test_jump.cpp -o /tmp/tj && /tmp/tj`. |
| `tools/record_raw.py` | Nagrywanie trybu RAW z USB do CSV (pyserial); `--dump` pobiera nagranie z pamięci urządzenia (4.0+). |
| `tools/test/replay.cpp` | Odtwarzanie nagrania DUMP tym samym kodem co na urządzeniu: `g++ -O2 -I firmware/liftup-sticks3 tools/test/replay.cpp -o /tmp/replay && /tmp/replay plik.csv [--dol] [--kostka] [--v]`. |
| `tools/test/test_lift_sim.cpp`, `tools/test/test_jump_takeoff.cpp` | Symulacje 3D (szum, bias, skala, kołysanie): prędkość przy różnym tempie, wynik na żywo, skok z prędkości odbicia. |
| `firmware/liftup-sticks3/mx_ratster.h`, `ratster_draw.h` | Moduł MX RATSTER (fw 4.2): po wyborze w MODULY zapis `boot=1` w Preferences i restart; po restarcie BLE startuje jako myszka HID „MX Ratster” (inny adres BT: `esp_base_mac_addr_set`, ostatni bajt XOR 0x5A), ruch ±2 px co 30–60 s. A = ON/OFF (`ratOn`), B = wyjście (restart). Opis: `docs/MX-RATSTER.md`, podgląd ekranu: `tools/test/preview_ratster.cpp` + `.py`. |
| `tools/test/mock/check_build.py` | Kompilacja firmware StickS3 na PC z atrapami M5Unified/BLE (wykrywa błędy składni przed wgraniem). |
| `docs/INSTALACJA.md` | Instalacja Arduino IDE od zera na macOS i testy na biurku. |
| `app/vbt-tracker.html` | Aplikacja webowa (Web Bluetooth + Chart.js + IndexedDB). Pojedynczy plik. |
| Pliki STL obudowy | Powstały we wcześniejszej sesji — **nie ma ich w tej paczce**; skopiować ręcznie z miejsca, gdzie były zapisane. |
| `Zrzut_ekranu_2026-07-22_o_18_04_10.png`, `20260722_2138585178907168361772205.jpg` | Zrzut menu Arduino IDE oraz zdjęcie spodu płytki (pady BAT). Dostępne w uploadach rozmowy. |

> Uwaga: pliki `.txt` wgrane wcześniej do rozmowy to **starsze wersje** firmware (bez charakterystyki `RESET`). Wiążąca jest wersja z `liftup-firmware.ino`.

### Aplikacja webowa — jak uruchomić
Web Bluetooth wymaga bezpiecznego kontekstu — **`file://` nie działa**. Opcje:
1. Lokalnie: w folderze z plikiem `python -m http.server 8000`, na telefonie (ta sama sieć Wi-Fi) w Chrome: `http://<IP-komputera>:8000/vbt-tracker.html` (IP: `ipconfig getifaddr en0`). Uwaga: na zwykłym `http://` z adresem IP Chrome może nie udostępnić Web Bluetooth (nie jest to "secure context", wyjątek mają tylko `localhost`/`https`). Jeśli tak się stanie → użyć opcji 2.
2. Hosting z HTTPS: GitHub Pages (zalecane na stałe).

### Co ma aplikacja
Przycisk Połącz/Rozłącz, status, duży licznik powtórzeń, ostatnia prędkość (kolor wg strefy) i czas, **wykres słupkowy na żywo** (wolniej = wyższy słupek; wysokość = `REF_MAX_V − prędkość`, `REF_MAX_V = 1.4`), kolory: niebieski ≥ 0.8 m/s, bursztynowy ≥ 0.4, czerwony poniżej (progi stref do dostrojenia), wybór ćwiczenia (zarzut / wyciskanie / przysiad), **Reset serii** (czyści i wysyła `RESET` do płytki), **Zapisz serię** i **historia treningów w IndexedDB** (lokalnie w przeglądarce; brak konta i synchronizacji). Wizualnie: ciemne tło, czcionki Oswald / Inter / IBM Plex Mono.

## 7. Znane problemy / do poprawy

- **Aplikacja webowa — wykres:** `addRepToChart` ma pozostałości po zmianie struktury danych; tooltip czyta `item.raw.actualV`, a dane to już zwykłe liczby → tooltip prawdopodobnie nie pokaże prędkości poprawnie. Naprawić (np. trzymać osobną tablicę prędkości rzeczywistych) i uprościć funkcję. Aplikacja **nie była jeszcze przetestowana** na telefonie z płytką.
- **Firmware — `while (!Serial);` w `setup()`**: na baterii (bez komputera) program **zawiesi się na starcie**. Przed pracą na baterii usunąć lub zastąpić limitem czasu.
- `delay(20)` w pętli = ok. 50 Hz próbkowania; całkowanie używa `dt` z `millis()` (rozdzielczość 1 ms). Rozważyć stałą częstotliwość próbkowania IMU i odczyt przez przerwanie/FIFO dla większej dokładności.
- Zaobserwowane wartości V rzędu 3.67 m/s w testach ręką są nierealne dla sztangi — zweryfikować na prawdziwych ruchach.
- Licznik `repCount` nie resetuje się między seriami bez komendy `RESET` lub restartu płytki.

## 8. Plan dalszych prac (kolejność robocza)

1. **Przetestować aplikację webową na telefonie** z płytką (hosting HTTPS), naprawić wykres.
2. **Nagrywanie surowych danych IMU do CSV** podczas prawdziwego ćwiczenia, odtwarzanie na komputerze (Python/JS) i strojenie progów bez wgrywania kodu za każdym razem (wyciągnąć logikę liczenia powtórzeń do osobnego, testowalnego modułu).
3. **Usypianie + wake-on-motion i odczyt % baterii — razem w jednym kroku:**
   - nRF52840 w głębokim uśpieniu ok. 5 µA; LSM6DS3 potrafi wybudzić przy wykryciu ruchu (wake-on-motion przez przerwanie INT). Przy 400 mAh w pracy ciągłej szacunkowo 10–20 mA (≈ 20–40 h; to **szacunek**, zmierzyć multimetrem).
   - **Brak fizycznego przełącznika** (decyzja: oszczędza miejsce i otwór w obudowie) — software sleep.
   - Odczyt baterii: pin **P0.14 musi być LOW** podczas odczytu (nigdy HIGH — grozi trwałym uszkodzeniem P0.31), ADC na **P0.31**. Przybliżenie procentu: ok. 4.2 V = 100 %, ok. 3.3 V = 0 % (krzywa LiPo nie jest liniowa → orientacyjnie). Wysyłać jako `BAT:xx` w wiadomości lub standardową usługą BLE Battery Service. Zweryfikować piny i procedurę w oficjalnej wiki Seeed przed implementacją.
4. **Test na prawdziwej sztandze** (przysiad, wyciskanie, zarzut), dostrojenie progów i stref kolorów.
5. **Lutowanie baterii**, montaż w obudowie 3D, test magnesów (siła dobrana po zważeniu urządzenia).
6. **Obudowa — dokończenie wydruku**: dwuczęściowa konstrukcja (Pod ≈ 30×40×20 mm, zaokrąglony prostopadłościan, magnesy neodymowe na spodzie + Case z rowkiem na gryf Ø28 mm i szczelinami na rzepy 25 mm przez całą szerokość). PETG na korpus, TPU na bumper (zarzut = zrzucanie sztangi). Do zrobienia: wiercenie wnęk na magnesy, podpory nad szczelinami 30 mm. W złożeniach wieloczęściowych STL widoczne krawędzie non-manifold na stykach — normalne.
7. **Natywna aplikacja — React Native** (JavaScript; biblioteka BLE `react-native-ble-plx`; wymaga Node.js i Android Studio) — alternatywa Flutter (`flutter_blue_plus`, język Dart). Format danych i protokół komend przenoszą się bez zmian. Dane: zacząć od lokalnego zapisu + eksport CSV/JSON; konta w chmurze (Firebase/Supabase) tylko jeśli będzie potrzebna synchronizacja.

## 9. Zasady pracy z tym projektem (wnioski)

- Oś dominująca ze znakiem, nie magnituda — inaczej nie ma kierunku ruchu.
- ZUPT jest niezbędny; nie śledzić pozycji.
- Płytka: pakiet **mbed-enabled** (ArduinoBLE). `file://` nie działa dla Web Bluetooth.
- Najpierw sprawdzać fakty w logach/Serial Monitorze (czy BLE wystartowało, który port), dopiero potem zmieniać kod.
- Zmiany robić małymi krokami i prosić użytkownika o wklejenie dokładnego komunikatu błędu.
- Przy poleceniach dla użytkownika w terminalu: jedna komenda na raz, z opisem, czego się spodziewać.
- Przydatne skille z repo `obra/superpowers`: `systematic-debugging`, `brainstorming`, `writing-plans`, `verification-before-completion`. Reszta (worktrees, subagenci, code review) to przesada dla tego projektu.
