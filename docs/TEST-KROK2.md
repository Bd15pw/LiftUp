# Test firmware krok 2 (licznik powtórzeń)

Wgrywasz tak samo jak w kroku 1 (patrz `INSTALACJA.md`, punkty 5–6). Po wgraniu w Serial Monitorze (115200, **New Line**) pierwsza linia to `LIFT UP firmware 2.4-krok2`.

## Co nowego widać w Serial Monitorze

Linia podglądu (10× na sekundę):
```
przechyl:   0.8 st | a_pion: -0.001 g | v: +0.00 m/s | max v: +0.00 | cisza | 180 Hz
```
- `cisza` – ciężar stoi, `ruch ` – trwa ruch, `czeka` – drga, ale jeszcze nie ruch.
- `v` – bieżąca prędkość w ruchu (bez korekty dryfu, tylko podgląd).
- Hz to liczba pomiarów na sekundę: zwykle **130–210**, może skakać. To normalne, każdy pomiar ma zapisany swój dokładny czas.

Po każdym powtórzeniu, gdy ciężar się zatrzyma, pojawia się:
```
# POWT 1 | srednia 0.52 m/s | szczyt 0.88 m/s | zakres 49 cm | czas 0.94 s
```
Liczy się **tylko ruch w górę** (faza robocza). Ruch w dół nie daje powtórzenia.

Od 2.4 każdy zakończony ruch daje też linię diagnostyczną:
```
# koniec ruchu | powtorzen: 1 | korekta dryfu: +0.04 m/s
```
Mała korekta (do ok. 0.3 m/s) = pomiar wiarygodny. `(duza)` = w czasie ruchu płytka mocno się obracała albo trzęsła i wynik jest niepewny.

Komendy (wpisz w polu u góry Serial Monitora i Enter): `INFO` (stan urządzenia), `RESET` (nowa seria, licznik od 1), `RAW` / `DEBUG` / `STOP`.

## Testy

**Nie obracaj płytki w czasie ruchu.** Trzymaj ją płasko, jakby leżała na tacy, i przesuwaj tylko w górę i w dół. Sztanga się nie obraca, ręka tak, i to psuje pomiar w ręku.

Na końcu każdego ruchu **przytrzymaj płytkę nieruchomo ok. 1 s**: oprzyj rękę o coś, np. o futrynę. Wynik pojawia się dopiero, gdy urządzenie uzna, że ciężar stoi. W ręku to trudniejsze niż na sztandze, bo ręka drży.

| Test | Co zrobić | Czego się spodziewam |
| --- | --- | --- |
| A. Spokój | Płytka leży 10 s | `cisza`, 130–210 Hz, **żadnego** `# POWT` |
| B. INFO | Wpisz `INFO` | średnia częstotliwość 130–210 Hz, `przerwy > 50 ms` blisko 0 |
| C. Miarka 50 cm | Przyklej miarkę do futryny. Trzymaj płytkę przy znaczniku 100 cm (1 s), przesuń do 150 cm i przytrzymaj (1 s). Powtórz 5× | 5 linii `# POWT`, zakres ok. **50 cm** (±5 cm) |
| D. W dół | Ze 150 cm na 100 cm i przytrzymaj | **brak** nowego `# POWT` |
| E. „Przysiad” | Stój, płytka w ręku przy brzuchu. 1 s spokoju, zrób przysiad i wstań, 1 s spokoju | 1 powtórzenie, zakres podobny do głębokości przysiadu |
| F. Seria | Wpisz `RESET`, potem 3× test C coraz wolniej | numery 1, 2, 3, średnia prędkość maleje |

**Co mi odesłać:** wynik `INFO`, wszystkie linie `# POWT` z testów C–F i informację, czy w teście A pojawiło się jakieś fałszywe powtórzenie.

## Telefon (opcjonalnie)

Stara aplikacja i nRF Connect dostają wynik jak dawniej (`REP:3,V:0.45,T:620`), tylko że **V to teraz średnia prędkość fazy w górę** (dawniej była to błędnie prędkość opuszczania). W nRF Connect: połącz z `Bartek-LiftUp`, włącz Notify na `19B10001`. Nowa aplikacja (krok 3) użyje dokładniejszej paczki z `19B10003`.
