# MX RATSTER — stick jako myszka (Teams zawsze zielony)

Modul MX RATSTER zamienia M5StickS3 w myszke Bluetooth. Co 30–60 sekund
przesuwa kursor o 2 piksele w bok i od razu z powrotem, wiec kursor stoi
w miejscu, a komputer widzi "ruch myszki" i Teams nie zmienia statusu na
"Z dala". Na ekranie szczur w garniturze: **pisze** na klawiaturze, gdy
modul dziala (ON), **spi**, gdy jest wylaczony (OFF) albo komputer nie jest
polaczony.

Na komputerze stick widac jako myszke o nazwie **MX Ratster**.

> Uwaga: czesc firm zabrania takich "ruszaczy myszki" w regulaminie IT.
> Sprawdz u siebie, zanim uzyjesz go na sluzbowym laptopie.

## 1. Wgranie (raz)

Tak samo jak zwykle (instrukcja `docs/INSTALACJA-STICKS3.md`):

1. Otworz `firmware/liftup-sticks3/liftup-sticks3.ino` w Arduino IDE.
   W tym samym folderze musza byc pliki `mx_ratster.h` i `ratster_draw.h`
   (sa w paczce zip).
2. Stick w tryb wgrywania: przytrzymaj boczny przycisk zasilania ok. 2 s,
   az zacznie migac zielona dioda.
3. Kliknij **Upload** (strzalka). Na koncu ma byc `Hard resetting...`.
4. Kliknij raz boczny przycisk zasilania — pojawi sie ekran **MODULY**.

Nic nie trzeba doinstalowywac: myszka korzysta z biblioteki Bluetooth,
ktora juz jest w pakiecie M5Stack.

## 2. Uruchomienie modulu

1. Na ekranie MODULY: **B** przesuwa na **MX RATSTER**, **A** wybiera.
2. Stick uruchomi sie ponownie (ok. 2 s) i pokaze szczura.

Przyciski w module:

| Przycisk | Co robi |
|---|---|
| A | ON / OFF (stick pamieta wybor) |
| B | wyjscie do MODULY (stick uruchomi sie ponownie) |

Wylaczenie i wlaczenie sticka tez wraca do ekranu MODULY.

## 3. Sparowanie z komputerem (raz)

Dopoki komputer nie jest polaczony, po prawej stronie ekranu jest napis
**"sparuj w BT: MX Ratster"**, a przy "BT" na gorze `BT --`.

**Mac:** menu Apple → Ustawienia systemowe → Bluetooth → na liscie
"Urzadzenia w poblizu" znajdz **MX Ratster** → **Polacz**.

**Windows 11:** Ustawienia → Bluetooth i urzadzenia → **Dodaj urzadzenie**
→ **Bluetooth** → **MX Ratster**.

Po polaczeniu na gorze ekranu pojawi sie zielone `BT ok`, a szczur zacznie
pisac (jesli jest ON). Pod ON widac licznik ruchow i za ile sekund bedzie
nastepny. Nastepnym razem komputer polaczy sie sam.

Na sluzbowym laptopie parowanie Bluetooth moze byc zablokowane przez IT —
wtedy myszka nie pojawi sie na liscie.

## 4. Bateria

Bluetooth i ekran ciagle pracuja, wiec bateria 250 mAh wystarczy na kilka
godzin (to szacunek, nie pomiar). Na caly dzien najlepiej podlaczyc stick
kablem USB-C do laptopa albo ladowarki — kabel tylko zasila, myszka dalej
dziala przez Bluetooth.

## 5. Gdyby cos nie dzialalo

- **Nie widac "MX Ratster" na liscie:** upewnij sie, ze na sticku jest
  szczur (a nie menu MODULY). Na Macu wylacz i wlacz Bluetooth.
- **Bylo polaczone, przestalo:** na komputerze "Zapomnij urzadzenie"
  MX Ratster i sparuj od nowa.
- **Kursor sie nie rusza:** sprawdz, czy jest ON i `BT ok`. Ruch jest
  co 30–60 s i ma tylko 2 piksele, wiec trudno go zauwazyc — licznik
  "ruchy" na ekranie rosnie po kazdym.
- **Telefon z aplikacja LIFT UP:** w trybie MX RATSTER stick ma inny adres
  Bluetooth niz w LIFT UP, wiec laptop nie przechwyci go na silowni.

## Dla ciekawskich

- `mx_ratster.h` — Bluetooth jako myszka (HID), ruchy kursora, przyciski.
  Odstep i wielkosc ruchu: `RAT_MIN_S`, `RAT_MAX_S`, `RAT_STEP_PX`.
- `ratster_draw.h` — rysowanie szczura. Podglad na komputerze bez sticka:
  `g++ -I firmware/liftup-sticks3 tools/test/preview_ratster.cpp -o /tmp/pr && /tmp/pr > /tmp/rat.txt && python3 tools/test/preview_ratster.py /tmp/rat.txt podglad.png`
