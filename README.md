# A* Path Finding in C++

Five variants of the A* search algorithm, each solving a different routing
problem: packet routing in a mesh network, 3D submarine navigation, risk-aware
routing, grid movement in a game, and wire routing on a circuit board.

Every task returns the path as a singly linked list of `PathNode`s
(start → goal), each carrying the `f`, `g` and `h` values the search found.

## Tasks

| # | Function | Problem | Edge cost | Heuristics (`mode`) |
|---|----------|---------|-----------|---------------------|
| 1 | `findMeshPath` | Mesh network routing with a congestion penalty | `w(u,v) + 0.1 × degree(v)` | hop count to the goal × smallest edge weight |
| 2 | `findAUVPath` | Underwater vehicle moving between 3D stations | `w(u,v) × (1 + \|Δz\| / 100)` | 1 Manhattan, 2 Euclidean, 3 Chebyshev |
| 3 | `findProbabilisticPath` | Trade-off between distance and risk | `dist + λ × risk` (also reports the path's survival probability) | 1 Manhattan, 2 Euclidean, 3 Chebyshev |
| 4 | `findGamePath` | 8-direction grid movement, no corner cutting, slow terrain | 1 per step (2 on slow cells), × 1.5 diagonally | 1 Manhattan, 2 Chebyshev, 3 Euclidean |
| 5 | `findPCBPath` | PCB trace routing with a penalty for bends | 1 straight / 1.5 diagonal, +0.5 per change of direction | 1 Manhattan, 2 Chebyshev, 3 Euclidean |

All five functions return `nullptr` when no path exists.

## Implementation notes

- Only the standard headers `<iostream>`, `<fstream>`, `<string>`, `<cmath>`,
  `<vector>` and `<algorithm>` are used. The open list is a binary heap built
  with `std::push_heap` / `std::pop_heap` instead of `std::priority_queue`.
- Ties on `f` go to the smaller `h`, then to the node inserted first. Each
  state is expanded once (closed set).
- Task 5 also fills the given weight matrix with the grid's graph, and it
  searches over (cell, incoming direction) pairs so the bend penalty is exact.

## Files

| File | Contents |
|------|----------|
| `PathNode.h` / `PathNode.cpp` | The `PathNode` struct, `createNode` and `freePath` |
| `Algo.h` / `Algo.cpp` | The five task functions |
| `main.cpp` | Demo: sample inputs for every task, printed with `printPath` |
| `submit_task1.cpp` … `submit_task5.cpp` | Each task as a standalone file |
| `make_submission.sh` | Merges the sources into one self-contained `submission.cpp` |

## Build and run

Requires a C++11 compiler (tested with g++ from MSYS2 UCRT64).

```sh
g++ -Wall -Wextra -std=c++11 PathNode.cpp Algo.cpp main.cpp -o astar
./astar
```

In VS Code, the default build task (`Ctrl+Shift+B`) does the same.

Sample output (Task 1):

```
Solution Path:
Node: 0 | f: 2 | g: 0 | h: 2
Node: 2 | f: 2.2 | g: 1.2 | h: 1
Node: 3 | f: 2.4 | g: 2.4 | h: 0
```

To regenerate the single-file version:

```sh
sh make_submission.sh
```
