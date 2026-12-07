# Rubik's Cube Solver — make.fun entry (v2)

A Kociemba two-phase solver for the make.fun bounty "Build the best Rubik's Cube solver" (6 December 2026), with a premove (neighbour) attack as its final stage.

The two-phase search (cubie model, coordinate move tables, BFS pruning tables, adapted from the kit's MIT baseline) does not stop at the first solution: its IDA* keeps deepening against a bound of best-length − 1, and every cube is searched in six views (identity, two whole-cube rotations onto the two-phase U/D axis, and the inverse cube) with solutions mapped back and passed through a move reducer. On top of that, any cube still at 20+ moves goes through the premove attack: for each of the 18 moves m, the neighbour cube C+m and its inverse are searched for a solution of at most best−2 moves, so prepending m solves C in best−1. Two-phase decompositions plateau at 19–20 moves, but a cube one move away is a different two-phase problem whose tree may hold the shorter decomposition. All budgets are node counts, never wall-clock time, so two runs produce byte-identical output.

Practice-set result: 711,299 points vs the house two-phase baseline's 585,405 and this solver's own two-phase stage's 700,906 (average solution 18.9 moves over ten 16–18-move scrambles; the premove attack cracked two of the four cubes stuck at 20).

Run: `node main.ts` reads sets from `/input/<id>/cube.txt` and writes `/output/<id>/solution.txt` (Node 22, erasable TypeScript syntax only).
