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
   U góry powinny być cztery zakładki: `liftup-sticks3.ino`, `imu_fusion.h`, `jump_detector.h`, `rep_detector.h`.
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

Na Twoim Macu wgrywanie działa tylko z trybu wgrywania, więc **za każdym razem najpierw zrób punkt 6**, a po wgraniu kliknij raz przycisk zasilania.

1. Kliknij strzałkę **Upload** (→) u góry.
2. Pierwsza kompilacja trwa kilka minut. Postęp widać na dole (`Writing at ... (xx %)`).
3. Sukces = na końcu napis `Hard resetting via RTS pin...` (albo podobny z `Leaving...`).
4. Jeśli ekran pozostaje czarny po wgraniu w trybie z punktu 6, **kliknij raz** przycisk zasilania (restart).

Najczęstsze błędy:
- `Failed to connect to ESP32-S3` / `No serial data received` → zrób punkt 6 i spróbuj jeszcze raz.
- `M5Unified.h: No such file or directory` → nie zainstalowana biblioteka (punkt 3).
- `Sketch too big` → **Tools → Partition Scheme** i wybierz opcję z większym miejscem na aplikację (np. `8M with spiffs` albo `Huge APP`).

## 8. Test na biurku

1. Od wersji 4.1 na starcie pojawia się ekran **MODULY** (lista modułów urządzenia: na razie **LIFT UP** i **WYLACZ**). Wybierz **LIFT UP** (A), wtedy pojawi się **menu: LIFT / JUMP / RSI / < MODULY**.
   - Przycisk **B** = następna pozycja, przycisk **A** = wybierz (podpowiedź jest na dole ekranu).
   - **< MODULY** wraca do ekranu startowego.
   - RSI pokazuje na razie „Wkrotce”.
   - Jeśli A i B działają odwrotnie niż opisane, napisz mi.
2. **Połóż urządzenie nieruchomo na stole**, wybierz **LIFT**. Pojawi się „KALIBRACJA” (ok. 1 s). Jeśli się ruszało, kalibracja powtórzy się sama.
3. Ekran LIFT:
   - duża liczba po lewej = **średnia prędkość fazy w górę** ostatniego powtórzenia (m/s), kolor: niebieski ≥ 0,8, pomarańczowy ≥ 0,4, czerwony poniżej,
   - po prawej: liczba powtórzeń (**POWT**), **tempo** (np. `1.4-0.3-0.8` = sekundy w dół - pauza na dole - w górę), zakres ruchu (**ROM**), **spadek** prędkości względem najlepszego powtórzenia w serii (czerwony od 20 %),
   - na dole słupki powtórzeń w serii (wyższy = szybciej),
   - u góry: `BT ok` gdy telefon połączony, procent baterii.
4. Przyciski w LIFT:
   - **A** (klik) = nowa seria (licznik od zera, znowu czeka na ustawienie się),
   - **A przytrzymaj 1 s** = ponowna kalibracja (urządzenie musi leżeć nieruchomo),
   - **B** = powrót do menu (wyniki serii zostają),
   - **B przytrzymaj 1 s** = przełącz start serii: **z góry** (przysiad, ławka) / **z dołu** (martwy ciąg, wyciąg, zarzut). Urządzenie to zapamiętuje.
5. Test ruchu (start **z góry**, tak jak przysiad): po kalibracji ekran pokazuje **ZDEJMIJ SZTANGE**. Weź urządzenie do ręki (to „zdjęcie ze stojaka”), potem trzymaj je spokojnie. Pasek się zapełnia, po 4 s jest **pik** i zielony ekran **GOTOWE**. Teraz opuść urządzenie płynnie ok. 50 cm, chwilę zatrzymaj i unieś z powrotem. Po zatrzymaniu na górze pojawi się powtórzenie. Trzymaj urządzenie bez obracania, na sztandze tak właśnie będzie. Szczegóły w punkcie 12, a test gotowości opisuje `docs/TEST-GOTOWOSCI.md`.

## 9. Test trybu JUMP

> **Od wersji 4.0 zalecane miejsce to PAS (biodro), nie kostka.** Na kostce nogi ruszają się w locie (podkurczanie), urządzenie brało to za lądowanie i wyniki wychodziły za niskie (u Ciebie ok. 20 cm).

Urządzenie ma dwa ustawienia (na ekranie JUMP: **przytrzymaj B 1 s**, albo przyciski **Pas / Kostka** w aplikacji; zapamiętuje po wyłączeniu):
- **PAS** (domyślnie): urządzenie mocno przy pasku spodni albo na pasie, z boku biodra. Wysokość liczona z **prędkości odbicia** (tak liczą platformy dynamometryczne). Przed każdym skokiem **stój spokojnie 1–2 s**. Sposób lądowania nie ma znaczenia, można nawet skakać na skrzynię.
- **KOSTKA**: wysokość z **czasu lotu** (jak mata do skoków). Ląduj na prostych nogach, nie skacz na skrzynię.

1. Przyczep urządzenie mocno (rzep, taśma, klips na pas). Nie może się luźno ruszać, bo luźne urządzenie „podskakuje” samo i psuje pomiar.
2. W menu wybierz **JUMP** (B, potem A). Tu nie ma kalibracji, a ułożenie urządzenia nie ma znaczenia. U góry ekranu widać `JUMP pas` albo `JUMP kostka`.
3. Stój spokojnie 1–2 s, potem skacz w górę (z zamachem rąk albo bez).
4. Po wylądowaniu na ekranie pojawi się:
   - duża liczba: **wysokość skoku w cm**,
   - **SKOKI** (licznik), **max** (najlepszy skok w serii),
   - na pasie: **z lotu** = wynik drugą metodą, dla porównania (przy lądowaniu na prostych nogach obie liczby powinny być blisko siebie). Napis `z lotu (stoj 1s!)` znaczy, że przed skokiem nie było spokojnego stania i wynik jest tylko z czasu lotu,
   - na kostce: **lot** (czas w powietrzu w ms),
   - na dole słupki skoków (zielony = najlepszy albo blisko niego).
5. Przyciski: **A** = nowa seria, **B** = menu.
6. U góry pojawia się „* lot”, gdy urządzenie uważa, że jesteś w powietrzu.

Uwaga o skrzyni: wskoczenie na skrzynię 50 cm **nie znaczy**, że wyskok to 50 cm. Przy skoku na skrzynię podkurczasz nogi, więc stopy idą w górę dużo bardziej niż biodra. Skok 50 cm na skrzynię to zwykle ok. 30–40 cm wyskoku (CMJ). Do porównania lepszy jest skok w miejscu.

Jak to liczy na kostce: mierzy czas lotu (od oderwania stóp do lądowania) i z tego liczy wysokość. Tak samo robią maty do skoków. Żeby wynik był dokładny:
- **ląduj na palcach i z prostymi nogami**, tak jak się odbijasz. Jeśli podkurczysz nogi przed lądowaniem, lot się wydłuży i wynik będzie za wysoki (na macie tak samo),
- nie skacz w przód, tylko w górę.

Sprawdzenie dokładności (gdy będziesz chciał): nagraj skok telefonem w zwolnionym tempie (np. aplikacja **My Jump**) i porównaj wynik. Napisz mi kilka par liczb, a dostroję progi.

Jeśli skok zostanie odrzucony, po prawej stronie ekranu przez 5 s widać na czerwono **X** i powód:
- `za krotki`: lot poniżej 0,15 s,
- `za dlugi`: lot powyżej 1 s,
- `malo lotu`: w trakcie „lotu” urządzenie mało było w nieważkości (np. luźno przyczepione).

Pod spodem jest czas lotu w ms i procent nieważkości. Przepisz mi te liczby, jeśli skoki są odrzucane.

Jeśli skok się nie liczy albo liczy się przy chodzeniu, wpisz w Serial Monitorze `DEBUG` (w trybie JUMP) i wklej mi kilka linii z momentu skoku.

## 10. Wyniki na telefonie (Bluetooth)

Aplikacja działa w **Chrome na Androidzie** (na iPhonie Bluetooth w przeglądarce nie działa).

**Raz: włączenie strony z aplikacją (GitHub Pages)**
1. Na komputerze wejdź na <https://github.com/Bd15pw/LiftUp/settings/pages> (musisz być zalogowany).
2. W **Build and deployment → Source** wybierz **Deploy from a branch**.
3. W **Branch** wybierz `claude/project-thread-dnrx2b` (po połączeniu zmian do `main` przestawisz na `main`), folder **/ (root)**, kliknij **Save**.
4. Po 1–2 minutach u góry tej strony pojawi się adres strony. Aplikacja będzie pod adresem:
   **https://bd15pw.github.io/LiftUp/**

**Za każdym razem: połączenie**
1. Na telefonie włącz **Bluetooth** i **lokalizację** (Android wymaga lokalizacji do szukania urządzeń Bluetooth).
2. Włącz M5StickS3 i wybierz tryb (LIFT albo JUMP).
3. Otwórz w **Chrome** adres **https://bd15pw.github.io/LiftUp/**.
   Wskazówka: w menu Chrome (⋮) wybierz **Dodaj do ekranu głównego**, wtedy aplikacja będzie miała własną ikonę.
4. Kliknij **Połącz**, wybierz z listy **Bartek-LiftUp** i **Sparuj / Połącz**.
5. Status zmieni się na „Połączono”, a na ekranie urządzenia pojawi się `BT ok`.
6. Aplikacja sama przełącza się na **LIFT** albo **JUMP** zależnie od tego, co jest na ekranie urządzenia. Każde powtórzenie albo skok pojawia się na telefonie od razu, ze słupkiem i wartością.
7. **Nowa seria** zeruje licznik na telefonie i w urządzeniu. **Zapisz serię** zapisuje ją w historii (historia jest w telefonie, w tej przeglądarce).

Jeśli **Bartek-LiftUp** nie pojawia się na liście: sprawdź lokalizację, wyłącz i włącz Bluetooth w telefonie, zrestartuj urządzenie (1 klik zasilania). Telefon może być połączony tylko z jednym urządzeniem naraz.

## 11. Podgląd na komputerze (opcjonalnie)

1. **Tools → Serial Monitor**, ustaw **115200 baud** i **New Line**.
2. Wejdź w tryb LIFT albo JUMP, w polu u góry Serial Monitora wpisz `DEBUG` i Enter. Zobaczysz 10 linii na sekundę z prędkością i częstotliwością (powinno być ok. **200 Hz**).
3. `INFO` pokazuje średnią częstotliwość, przerwy i baterię. `STOP` wyłącza podgląd. `RAW` = surowe dane do nagrywania (`tools/record_raw.py`).

Nie włączaj jednocześnie XIAO i M5StickS3 (oba mają tę samą nazwę Bluetooth).

## 12. Start serii, tempo i test gotowości (od wersji 3.3)

### Start serii: zdejmowanie sztangi się nie liczy

Kalibracji **nie trzeba** robić przed każdą serią. Robisz ją raz na początku treningu (urządzenie przyczepione do sztangi, sztanga leży na stojaku), a potem urządzenie samo pilnuje ustawienia w trakcie ruchu i poprawia się w każdej chwili spokoju. Dlatego nie ma kalibracji „po 8 s”: kalibracja w czasie zdejmowania sztangi byłaby niedokładna, a nie jest potrzebna.

Jak wygląda seria (start **z góry**, np. przysiad):
1. Kliknij **Nowa seria** (w telefonie albo przycisk A). Ekran: **ZDEJMIJ SZTANGE**.
2. Wejdź pod sztangę, zdejmij ją, wyjdź ze stojaka. Te ruchy się nie liczą.
3. Stań w pozycji startowej i **stój spokojnie 4 s** (oddychanie i lekkie drgania nie przeszkadzają). Na ekranie zapełnia się pasek.
4. **Pik** w urządzeniu i w telefonie, zielony ekran **GOTOWE**. Zaczynaj.
5. Dodatkowo: przy starcie z góry powtórzenie liczy się tylko, gdy sztanga najpierw zjedzie w dół (min. 8 cm). Zdjęcie sztangi to sam ruch w górę, więc nigdy nie będzie powtórzeniem, nawet gdyby pik był za wcześnie.

Start **z dołu** (martwy ciąg, wyciąg, zarzut): po „Nowa seria” stań przy ciężarze i stój spokojnie 4 s, pik, zaczynaj od ruchu w górę.

Czas spokoju (2 do 6 s) wybierasz w aplikacji: **Czas na ustawienie się**. Start z góry albo z dołu ustawia się sam po wyborze ćwiczenia w aplikacji (albo B przytrzymaj 1 s na urządzeniu).

### Tempo i czas pod napięciem (TUT)

Dla każdego powtórzenia urządzenie mierzy:
- **d** = faza w dół (ekscentryczna), w sekundach,
- **p** = pauza na dole,
- **g** = faza w górę (koncentryczna).

W aplikacji: **Tempo d-p-g** (np. `1.4-0.3-0.8`), **TUT powt.** (suma dla powtórzenia) i **TUT seria** (suma całej serii). Na urządzeniu tempo jest po prawej stronie ekranu.
Przy starcie z dołu pierwsze powtórzenie nie ma fazy w dół (ciężar leżał), więc pokazuje tylko fazę w górę. Kolejne liczą opuszczenie poprzedniego powtórzenia i czas na dole (do 5 s; dłuższy postój to już odpoczynek, nie pauza).

### Test gotowości (3 skoki CMJ)

1. Urządzenie **na pasie** (od wersji 4.0). Połącz telefon.
2. Aplikacja → zakładka **JUMP** → **Start testu**. Urządzenie samo przejdzie w tryb JUMP.
3. 3 skoki CMJ: ręce na biodrach, **1–2 s spokojnego stania**, szybkie ugięcie nóg i skok na maksa. 10 do 15 s przerwy między skokami.
4. Po 3. skoku aplikacja pokaże wynik i zapisze go w historii.

Aplikacja porównuje tylko testy zrobione tą samą metodą i firmware 4.0 lub nowszym (stare wyniki z kostki były zaniżone). Dlatego po aktualizacji średnia zbiera się od nowa. Pierwsze 3 testy zbierają Twoją średnią. Od 4. testu aplikacja porównuje średnią z 3 skoków z Twoją średnią z ostatnich 10 testów:
- **+5 % i więcej**: ŚWIETNA FORMA,
- **od -5 % do +5 %**: ŚWIEŻY (norma),
- **od -10 % do -5 %**: LEKKO ZMĘCZONY,
- **poniżej -10 %**: ZMĘCZONY.

To progi na start. Po kilku tygodniach testów można je dopasować do Ciebie. Żeby porównanie miało sens, rób test zawsze tak samo: o podobnej porze, po tej samej krótkiej rozgrzewce, przed treningiem.

### Nowe komendy (Serial Monitor albo Bluetooth)

`START:GORA`, `START:DOL`, `HOLD:4` (sekundy spokoju), `LIFT`, `JUMP` (przejście do trybu). `INFO` pokazuje też te ustawienia i licznik odrzuconych ruchów w górę bez zejścia.

## 13. Wersja 4.0: poprawki po pierwszym teście na siłowni

**Prędkość sztangi.** W wersji 3.3 wolny, równy ruch (np. powolne schodzenie w przysiadzie) wyglądał dla urządzenia jak bezruch. Część ruchu znikała z obliczeń i prędkości wychodziły błędne, często podobne dla wszystkich powtórzeń. Teraz bezruch to tylko taki moment, w którym policzona prędkość jest bliska zera. Na symulacji wolne i szybkie powtórzenia w jednej serii wychodzą poprawnie (np. 0,93 / 0,41 / 0,25 m/s zamiast podobnych liczb).

**Wynik na żywo.** Wynik powtórzenia jest teraz ok. 0,1–0,2 s po dojściu do góry (wcześniej dopiero po serii). Najdokładniej wychodzi, gdy u góry na chwilę się zatrzymasz (zwykły oddech wystarczy). Bez zatrzymania też działa, wynik pojawia się, gdy zaczniesz schodzić.

**Nagrywanie w pamięci.** Urządzenie w trybie LIFT i JUMP zapisuje ostatnie minuty surowych danych w pamięci (dopóki go nie wyłączysz). Dzięki temu możesz po treningu przesłać mi dokładnie to, co się działo, a ja sprawdzę na komputerze, co urządzenie policzyło, i dostroję progi bez zgadywania. Jak pobrać nagranie:
1. Po treningu **nie wyłączaj** urządzenia (po wyłączeniu nagranie znika).
2. Podłącz je kablem do Maca. Zamknij Serial Monitor w Arduino IDE.
3. W Terminalu, w folderze projektu (jedna komenda):
   ```
   python3 tools/record_raw.py /dev/cu.usbmodem14201 trening.csv --dump
   ```
   Spodziewaj się: `# DUMP start ...`, potem licznik próbek i na końcu `Zapisano ... probek`. Plik `trening.csv` wyślij mi.

Ile minut mieści pamięć, pokazuje komenda `INFO` w Serial Monitorze (linia `nagranie w pamieci`). Jeśli jest tam „zwykla pamiec - krotko”, w Arduino IDE włącz **Tools → PSRAM → OPI PSRAM** (jeśli taka opcja jest) i wgraj ponownie. Przy teście na siłowni zapisz sobie, co robiłeś po kolei (np. „przysiad 60 kg ×5: 2 wolne, 3 szybkie; potem 3 skoki”), wtedy łatwiej porównać.

Nowe komendy: `PAS`, `KOSTKA` (miejsce urządzenia w JUMP), `DUMP` (wyślij nagranie), `RECCLR` (wyczyść nagranie).

## 14. Wersja 4.1: menu modułów i wyłączanie z menu

**Ekran startowy MODULY.** Urządzenie ma teraz listę modułów. Na razie jest jeden, **LIFT UP** (w nim LIFT / JUMP / RSI jak wcześniej). Kolejne moduły dopiszemy jako nowe pozycje tej listy. W kodzie to tablica `MODULES` w `liftup-sticks3.ino`.

**Wyłączanie z menu.** Na ekranie MODULY wybierz **WYLACZ** (B, aż będzie różowe, potem A). Urządzenie zapyta **Wylaczyc?**: **A** = tak, **B** = nie. Włączasz jak zawsze bocznym przyciskiem zasilania.
- Jeśli kabel USB jest podłączony, stick może się nie wyłączyć do końca (zasila go komputer). Wtedy pokaże „Odlacz USB albo 2x boczny przycisk” i uśnie. Napisz mi, jak zachowa się u Ciebie bez kabla.
- Po wyłączeniu nagranie z pamięci znika (punkt 13), więc przed wyłączeniem pobierz `DUMP`, jeśli jest potrzebne.

**Kolory.** Menu ma kolory jak grafiki flagIQ.lab: prawie czarne tło, różowe zaznaczenie (#FF1F8E), jasny róż na akcenty. Kolory stref prędkości (niebieski / pomarańczowy / czerwony) zostały, bo niosą informację. Wszystkie kolory są w jednym miejscu na górze pliku (stałe `COL_...`).
