# Farlight Cube

A two-phase Rubik's Cube solver (Kociemba's algorithm), written from scratch
in a single dependency-free `main.ts` for Node 22.

## How it works

Phase 1 brings the cube into the subgroup G1 — every edge and corner
oriented, the four middle-slice edges in the middle slice — using all 18
moves. Phase 2 finishes the cube with only the moves that stay inside G1
(quarter turns of U and D, half turns of R, L, F and B).

Both phases are iterative-deepening A* over exact coordinate systems
(flip 2048, twist 2187, slice 495; corner/edge permutations 40320),
guided by pruning tables built once at startup by breadth-first search.
The search is budgeted in nodes, never in wall time, so two runs on the
same set write byte-identical answers. Solutions stop early at 14 moves
or better, and the search keeps polishing until it proves it cannot do
shorter within the node budget.

## Practice set

Measured on the kit's practice set (10 cubes) with the kit's own scorer:
score **663,744** against the house baseline's 597,000 (strictly above, so
it qualifies for a place), average 19.8 moves per cube, all 10 instances
answered, about 12.5 seconds for the whole set — inside the 60-second
wall — and two runs write byte-identical answers.

## Run

```
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads `/input/<id>/cube.txt` (or `$MAKEFUN_INPUT_DIR`), writes
`/output/<id>/solution.txt` for every instance in one run.

## Licence

MIT — see LICENSE.
