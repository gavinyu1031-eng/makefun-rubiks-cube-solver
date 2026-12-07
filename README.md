# Rubik's Cube Solver — make.fun entry

A Kociemba two-phase solver for the make.fun bounty "Build the best Rubik's Cube solver" (6 December 2026).

Instead of stopping at the first solution, the IDA* search keeps deepening against a bound of best-length − 1, and every cube is searched in six views (identity, two whole-cube rotations onto the two-phase U/D axis, and the inverse cube) with solutions mapped back and passed through a move reducer. All pruning tables are generated deterministically at startup; the search is budgeted in node counts, never wall-clock time, so two runs produce byte-identical output.

Practice-set result: 700,906 points vs the house two-phase baseline's 585,405 (average solution 19.1 moves over ten 16–18-move scrambles).

Run: `node main.ts` reads sets from `/input/<id>/cube.txt` and writes `/output/<id>/solution.txt` (Node 22, erasable TypeScript syntax only).
