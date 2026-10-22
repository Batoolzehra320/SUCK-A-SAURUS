# Graph Search (Usman) — Intelligent Vacuum-Cleaning Robot

**Owner:** Usman (CS-323 navigation / graph-search component)

**Code lives in one Jupyter file only:** `graph_search_navigation.ipynb`  
That notebook contains **Python code and nothing else** (no markdown cells). This file is the write-up: environment spec, design, algorithms, proofs, integration contract, and tests.

Other group members own the CSP scheduler and the final integration. They call Usman’s `search(grid, start, goal, algorithm)` (and optionally `execute_schedule(...)`) without depending on CSP code.

**Libraries:** Python 3 standard library only (`collections`, `heapq`, `re`, `os`). No pathfinding packages.

---

## Files

| File | Role |
|---|---|
| `graph_search_navigation.ipynb` | **Usman’s code** — loader, search, tests (run this) |
| `graph_search.md` | This document — all explanations and the teammate contract |
| `Environment.txt` | Group 16×16 map (not the course sample) |
| `Environment_Sample.txt` | 8×8 map used to prove nothing is hardcoded |
| `Environment_Error.txt` | Dirty cell fully enclosed by obstacles |

Run the notebook from the `SUCK-A-SAURUS` folder so the environment files resolve.

---

## Usman’s code map (`graph_search_navigation.ipynb`)

All of the following are defined in the single code cell of the notebook.

| Name | What it does |
|---|---|
| `GridEnvironment` | Stable grid object: `rows`, `cols`, `obstacles`, `dirty`, `charging_station` |
| `load_environment(filename)` | Parse any valid environment file (regex `(r,c)`, blank lines OK) |
| `validate_environment(grid)` | Flood-fill from charger; report unreachable dirty cells |
| `display_grid(grid, path=None, cleaned=None)` | Print the grid (`C`, `X`, `D1`…, `*`, `.`) |
| `get_successors(state, grid)` | Legal `UP/DOWN/LEFT/RIGHT` moves, that fixed order, cost 1 |
| `goal_test(state, goal_state)` | `state == goal_state` |
| `path_cost(path)` | `len(path)-1`; `None` if empty/`None`; `0` for a one-cell path |
| `heuristic(state, goal_state)` | Manhattan distance |
| `validate_path(path, grid, start, goal)` | Adjacent free cells, starts at start, ends at goal |
| `search(grid, start, goal, algorithm)` | `"BFS"` or `"A*"` (also `"UCS"`, `"GREEDY"`) |
| `execute_schedule(grid, charging_station, schedule, algorithm)` | Chain searches for the CSP teammate |

---

## 1. Environment specification

The group environment is stored in `Environment.txt`. It **must** differ from the course 8×8 sample.

| Item | Our environment |
|---|---|
| Grid | 16 × 16, zero-based `(row, column)`, top-left is `(0, 0)` |
| Obstacles | 8 cells forming a vertical wall at column 7 (rows 2–6) and a short horizontal wall at row 11 (columns 9–11) |
| Dirty locations | 6 distinct cells, labelled `D1`…`D6` in file order |
| Charging station | exactly 1, at `(0, 0)` — the robot starts here |
| Movement | `UP`, `DOWN`, `LEFT`, `RIGHT` only (no diagonals) |
| Constraints | charger, dirt, and obstacles occupy **different** cells; every dirty cell is reachable from the charger |

**File format** (one logical item per line; blank lines allowed):

1. Grid dimensions: `rows,columns`
2. Number of obstacles
3. Obstacle coordinates: `(r,c), (r,c), ...`
4. Number of dirty locations
5. Dirty coordinates (order defines `D1`, `D2`, …)
6. Charging-station coordinate

**`Environment.txt` contents:**

```
16,16
8
(2,7), (3,7), (4,7), (5,7), (6,7), (11,9), (11,10), (11,11)
6
(0,15), (4,12), (8,10), (10,3), (15,15), (15,0)
(0,0)
```

Dirty labels in file order: `D1=(0,15)`, `D2=(4,12)`, `D3=(8,10)`, `D4=(10,3)`, `D5=(15,15)`, `D6=(15,0)`.

`Environment_Sample.txt` (8×8) is used only to prove the loader and search are **not hardcoded**. `Environment_Error.txt` is the same **16×16** group world, with extra walls boxing in `D3` at `(8, 10)` so validation/search failures can be shown cleanly (this file may use more than 8 obstacles).

The notebook first reads `Environment.txt` as raw text and checks counts, uniqueness, in-bounds coordinates, and the required 16×16 / 8 / 6 / 1 shape. Reachability is checked later with `validate_environment`.

---

## 2. Environment loading and validation

`load_environment(filename)` is the only place that knows the file format. It never assumes 16×16, 8 obstacles, or our particular coordinates, so the course sample and an error file parse the same way.

**Design choices**

- Coordinates are matched with a regex `\(\s*(\d+)\s*,\s*(\d+)\s*\)`, so `(0,15)`, `( 0 , 15 )`, and extra spaces on the line all work.
- Blank lines are ignored; the six *logical* records still have to appear in order.
- Count lines are checked against the number of tuples on the following line. A mismatch is a parse error, not a silent truncate.
- The returned object is a small class (`GridEnvironment`) with a **stable** attribute layout teammates can rely on: `rows`, `cols`, `obstacles` (set of tuples), `dirty` (`OrderedDict` mapping `"D1"`… to `(r, c)`), `charging_station`.

### Reachability check and grid display

`validate_environment(grid)` flood-fills from the charging station through free 4-adjacent cells. It does **not** call `search`, so a bug in A\*/BFS cannot hide an unreachable dirty cell.

`display_grid(grid, path=None, cleaned=None)` prints row/column indices. Cell glyphs:

| Glyph | Meaning |
|---|---|
| `C` | charging station |
| `X` | obstacle |
| `D1`…`Dn` | remaining dirty cells |
| `*` | a cell on the optional path (free cells only; `C`/`X`/`D#` keep their labels) |
| `.` | free cell (including dirt listed in `cleaned`) |

---

## 3. Problem formulation (graph search)

This is a **single-source, single-goal** navigation problem. Multi-dirt tours are the CSP teammate’s job; this module only solves “go from cell A to cell B.”

| Component | Definition |
|---|---|
| **State** | Robot position `(row, col)` |
| **Initial / goal state** | Passed in as arguments — never hardcoded |
| **Actions** | `UP (-1,0)`, `DOWN (+1,0)`, `LEFT (0,-1)`, `RIGHT (0,+1)`, **always generated in that order** so equal-cost choices stay deterministic |
| **Transition** | Valid iff the resulting cell is inside the grid and is not an obstacle |
| **Step cost** | 1 per move |
| **Path cost** | Number of moves = `len(path) - 1` |
| **Heuristic (A\*)** | Manhattan distance \|Δrow\| + \|Δcol\| |

Because every action has the same cost, uninformed **BFS** is an optimal graph search. Because Manhattan never overestimates 4-directional unit-cost travel and satisfies the triangle inequality, **A\*** with this heuristic is also optimal (and typically expands fewer nodes).

---

## 4–5. Search algorithms (graph search)

Both algorithms use an **explored set** (graph search). Re-expanding a state through a longer path is not allowed, which keeps the branching under control on a grid.

### Shared rules

- **Nodes expanded** = a node is taken off the frontier *and its successors are generated*. Stale heap entries that we skip do **not** count. The goal node is not expanded (we return when it is dequeued, before generating its children). If `start == goal` we return immediately with **0** expansions.
- If `start` or `goal` is out of bounds or an obstacle, or if no path exists: return `(None, None, nodes_expanded)` — **no exception**.
- Goal test is performed **when a node is expanded** (dequeued), the same convention as standard A\*. BFS uses the same convention so expansion counts are comparable.
- `search(...)` validates every successful path with `validate_path`.

### BFS (uninformed)

FIFO frontier (`collections.deque`). With unit step costs, the first time a state is reached is via a shortest path, so we mark a state as seen when it is **generated** (enqueued) and never enqueue it twice.

### A\* (informed)

Priority queue ordered by **f = g + h**. Tie-break: **lower h**, then an **insertion counter**, so `heapq` never compares state tuples. Stale entries (a better `g` was already recorded) are skipped. Path is rebuilt from a parent map.

UCS and GREEDY are included only for the comparison table; the required pair is BFS + A\*.

---

## Why these algorithms are correct here

### Why Manhattan distance is admissible and consistent

A heuristic \(h(n)\) is **admissible** if \(h(n) \le h^*(n)\) for every node \(n\) (it never overestimates the true cheapest cost to the goal).

On this grid the robot may move only to the four orthogonal neighbours, and every move costs **1**. The cheapest possible number of moves from \((r_1,c_1)\) to \((r_2,c_2)\) in an *empty* grid is exactly

\[
h(n) = |r_1-r_2| + |c_1-c_2|.
\]

Obstacles can only make the real path **longer**, never shorter, so \(h(n) \le h^*(n)\). Therefore Manhattan is admissible, and A\* (which expands nodes in order of \(f = g + h\)) returns an **optimal** path.

A heuristic is **consistent** (monotone) if \(h(n) \le c(n,n') + h(n')\) for every successor \(n'\). For a 4-move of cost 1, the Manhattan distance changes by at most 1, so

\[
h(n) \le 1 + h(n').
\]

Consistency implies admissibility. With a consistent heuristic, the first time graph-A\* *expands* a node, \(g(n)\) is already optimal, so we do not need to reopen nodes in the explored set. That is why Usman’s A\* implementation never re-expands a state.

### Why BFS is complete and optimal here

**Completeness:** the state space is finite (\(rows \times cols\) free cells). Graph-BFS with an explored/generated set will eventually expand every reachable cell or find the goal, so it does not loop forever.

**Optimality:** every action has the **same** positive cost. BFS expands states in order of increasing depth, which is the same as increasing path cost. The first time the goal is dequeued, a shortest path has been found.

If step costs were unequal, BFS would *not* be optimal and we would need UCS or A\*.

### Completeness, optimality, and complexity (BFS vs A\*)

Let \(b\) be the branching factor (at most 4) and \(d\) the depth of the shallowest optimal solution.

| | BFS | A\* (Manhattan) |
|---|---|---|
| Complete on a finite grid? | Yes | Yes |
| Optimal here? | Yes (unit costs) | Yes (admissible / consistent \(h\)) |
| Time | \(O(b^{d})\) in the abstract tree; on a grid bounded by the number of free cells | Same worst case, but fewer expansions when \(h\) is informative |
| Space | Frontier can hold \(O(b^{d})\) nodes (all cells at the current depth) | Frontier of \(f\)-layers; typically smaller than BFS, still exponential in the worst case |

A\* expands fewer nodes than BFS whenever the heuristic ranks cells that lie on a short path to the goal above cells that do not. On an open floor, A\* follows the Manhattan “staircase”; BFS grows a diamond in every direction. Around our walls both still walk around the obstacle, but A\* does not flood as much of the far side of the grid. **Optimal path cost stays the same**; only the expansion count changes.

GREEDY (order by \(h\) only) can beat A\* on expansions but **is not optimal**. UCS with unit costs matches BFS on cost and is mainly a sanity check.

---

## Pseudocode (for the report)

These match Usman’s implementations in the notebook.

**Breadth-First Search (graph search, unit costs)**

```
function BFS(grid, start, goal)
    if start or goal is invalid: return (None, None, 0)
    if start = goal: return ([start], 0, 0)

    frontier ← FIFO queue containing start
    parent[start] ← None
    generated ← {start}          // enqueued or already processed
    nodes_expanded ← 0

    while frontier is not empty do
        state ← PopFront(frontier)
        if state = goal then
            return (Reconstruct(parent, start, goal), g, nodes_expanded)

        nodes_expanded ← nodes_expanded + 1
        for each (next, action, cost) in Successors(state, grid) do
            if next ∉ generated then
                generated.add(next)
                parent[next] ← state
                PushBack(frontier, next)

    return (None, None, nodes_expanded)
```

**A\* Search (graph search, consistent heuristic)**

```
function AStar(grid, start, goal)
    if start or goal is invalid: return (None, None, 0)
    if start = goal: return ([start], 0, 0)

    g[start] ← 0
    parent[start] ← None
    explored ← {}
    counter ← 0
    frontier ← min-heap of (f, h, counter, state)   // never compare states
    Push (h(start), h(start), counter, start)
    nodes_expanded ← 0

    while frontier is not empty do
        (f, h, _, state) ← PopMin(frontier)
        if this heap entry is stale: continue      // better g already recorded
        if state ∈ explored: continue

        if state = goal then
            return (Reconstruct(parent, start, goal), g[state], nodes_expanded)

        explored.add(state)
        nodes_expanded ← nodes_expanded + 1
        for each (next, action, step) in Successors(state, grid) do
            if next ∈ explored: continue
            tentative ← g[state] + step
            if tentative < g[next]  (or next unseen) then
                g[next] ← tentative
                parent[next] ← state
                counter ← counter + 1
                hn ← Manhattan(next, goal)
                Push (tentative + hn, hn, counter, next)

    return (None, None, nodes_expanded)
```

---

## Integration interface (for teammates)

Treat the following as frozen.

### Grid object (`GridEnvironment`)

| Attribute | Type | Meaning |
|---|---|---|
| `rows`, `cols` | `int` | Grid size |
| `obstacles` | `set` of `(r, c)` | Blocked cells |
| `dirty` | `OrderedDict` | `"D1"` → `(r, c)`, … in file order |
| `charging_station` | `(r, c)` | Start / dock |
| `in_bounds(state)`, `is_free(state)` | methods | Occupancy tests |

Load with `grid = load_environment("Environment.txt")`. Do not rebuild this dict/class with different key names.

### `search(grid, start, goal, algorithm)`

| Argument | Meaning |
|---|---|
| `start`, `goal` | `(row, col)` tuples |
| `algorithm` | `"BFS"` or `"A*"` (also `"UCS"`, `"GREEDY"`) |

**Return contract:** `(path, cost, nodes_expanded)`

| Outcome | `path` | `cost` | `nodes_expanded` |
|---|---|---|---|
| `start == goal` (and both free) | `[start]` | `0` | `0` |
| Path found | list of states, inclusive | `len(path) - 1` | ≥ 0 |
| No path (`None` means **failure**, not an empty path) | `None` | `None` | expansions performed (0 if endpoints were illegal) |

Callers must check `path is None`. Do not use `cost == 0` as a failure test (`start == goal` is a successful zero-cost path).

### `execute_schedule(grid, charging_station, schedule, algorithm)`

Walks a list of dirty labels (`"D1"`) or coordinates in order, chaining `search` from the charger through each stop. It does **not** automatically return to the charger unless the schedule includes that cell. This is the function the CSP output should feed.

Example:

```python
grid = load_environment("Environment.txt")
path, cost, nodes_expanded = search(grid, grid.charging_station, grid.dirty["D1"], "A*")
result = execute_schedule(grid, grid.charging_station, ["D1", "D6"], "A*")
```

---

## Testing and comparison

The notebook runs these cases:

1. **Group environment:** charger → each dirty cell; plus long cross-grid pairs that must detour around the walls (including `(4,0) → (4,15)` around the column-7 wall).
2. **Edge cases:** start equals goal; goal is an obstacle; start out of bounds. Start = goal must return a one-cell path and zero expansions. A goal sitting on an obstacle must return `(None, None, nodes_expanded)` without raising. Unreachable dirt is covered by `Environment_Error.txt`.
3. **Course sample file** `Environment_Sample.txt` — same API, different size, proves nothing is hardcoded.
4. **Error file** `Environment_Error.txt` — same 16×16 layout as the group map, plus an 8-cell box around `D3` at `(8, 10)`. `validate_environment` must report `D3`. `search` from the charger to `D3` must return `None`; other dirty cells (e.g. `D1` at `(0, 15)`) stay reachable.
5. **Malformed files:** wrong counts, overlapping cells, and out-of-bounds coordinates must raise a clear `EnvironmentError`.

Comparison table columns: **Start, Goal, Algorithm, Path, Path Cost, Nodes Expanded**.

BFS and A\* must agree on **path cost** for every solvable instance (both are optimal here). A\* should expand **fewer or equal** nodes on the open long-distance pairs. One path per algorithm is drawn on the group grid.

### Observed results (group environment)

| Pair | Cost (BFS = A\*) | BFS expansions | A\* expansions |
|---|---|---|---|
| charger → D1 `(0,15)` | 15 | 130 | 15 |
| charger → D2 `(4,12)` | 16 | 142 | 37 |
| charger → D3 `(8,10)` | 18 | 167 | 18 |
| charger → D4 `(10,3)` | 13 | 90 | 13 |
| charger → D5 `(15,15)` | 30 | 247 | 30 |
| charger → D6 `(15,0)` | 15 | 115 | 15 |
| `(4,0) → (4,15)` (around wall) | 21 | 226 | 47 |

On the full test suite, BFS and A\* costs matched on every solvable pair. A\* expanded fewer nodes on 15 pairs and tied on 1; BFS never expanded fewer.
