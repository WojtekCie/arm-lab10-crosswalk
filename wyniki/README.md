# Wyniki pomiarów

Każda linia `*_przejazdy.jsonl` to jeden przejazd: zdarzenia sędziego, czasy, a dla kolizji także tor robota i obiektu.
Podsumowanie: `python3 tools/podsumowanie.py wyniki`, nieudane przejazdy: `python3 tools/porazki.py wyniki`.

| Seria | Scenariusz | Wersja | Ziarno | Przejazdy |
|---|---|---|---|---|
| `easy` | easy | pełna | 205 | 20 |
| `default`, `default_b` | default | pełna | 201, 301 | 40 + 12 |
| `hard`, `hard_b`, `hard_c` | hard | pełna | 202, 203, 302 | 40 + 40 + 12 |
| `runner`, `runner_b` | runner_test | pełna | 204, 304 | 40 + 12 |
| `look_*` | jak w nazwie | sprawdź i jedź | 201, 202, 204 | 3 × 30 |
| `naive_*` | jak w nazwie | zielone, więc jedź | 201, 202, 204 | 3 × 30 |

Wszystkie serie wersji pełnej wykonano tym samym kodem robota. `*_percepcja.json` pochodzi tylko z serii `_b` i `_c`,
bo we wcześniejszych ewaluator źle wyznaczał przesunięcie zegara symulacji względem stempli czujników. Wyników przejazdów
ten błąd nie zmieniał, bo pochodzą ze zdarzeń sędziego.

Ziarno ustala ruch uliczny, ale nie czas pracy node'ów, więc powtórzony przejazd nie musi być identyczny.
