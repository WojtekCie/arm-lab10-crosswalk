# Measurement results

Each line of `*_runs.jsonl` is one run: referee events, times and, for collisions, the path of the robot and of the object.
Summary: `python3 tools/summary.py results`, failed runs: `python3 tools/failures.py results`.

| Series | Scenario | Version | Seed | Runs |
|---|---|---|---|---|
| `easy` | easy | full | 205 | 20 |
| `default`, `default_b` | default | full | 201, 301 | 40 + 12 |
| `hard`, `hard_b`, `hard_c` | hard | full | 202, 203, 302 | 40 + 40 + 12 |
| `runner`, `runner_b` | runner_test | full | 204, 304 | 40 + 12 |
| `look_*` | as in the name | check, then go | 201, 202, 204 | 3 × 30 |
| `naive_*` | as in the name | green, so go | 201, 202, 204 | 3 × 30 |

All series of the full version used the same robot code. After the measurements only texts were translated to English
(comments, messages, state names, field names in these files) and one unused constant was removed.
`*_perception.json` comes only from the `_b` and `_c` series, because in the earlier ones the evaluator estimated the offset
between the simulation clock and the sensor stamps incorrectly. That error did not affect the run results, which come from the referee events.

The seed fixes the traffic, but not the timing of the nodes, so a repeated run does not have to be identical.
