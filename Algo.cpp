#include "Algo.h"

#include <string>
#include <cmath>
#include <vector>
#include <algorithm>

namespace {

// ---------------------------------------------------------------------------
// Generic A* engine
//
// A "Problem" type must provide:
//   double h(int s) const;                              heuristic
//   bool   isGoal(int s) const;
//   double cost(int u, int v) const;                    cost of edge u -> v
//   void   neighbors(int u, std::vector<Edge>& out) const;
// States are integers in [0, numStates).
// ---------------------------------------------------------------------------

struct Edge {
    int to;
    double cost;
};

struct HeapItem {
    double f;
    double g;
    double h;
    long long order;  // insertion order, for deterministic FIFO tie-breaking
    int id;
};

// std heaps are max-heaps, so "less" means "lower priority".
// Priority: smaller f, then smaller h, then earlier insertion.
struct HeapCmp {
    bool operator()(const HeapItem& a, const HeapItem& b) const {
        if (a.f != b.f) return a.f > b.f;
        if (a.h != b.h) return a.h > b.h;
        return a.order > b.order;
    }
};

// A* with lazy deletion and re-opening, so it stays correct even when the
// heuristic is admissible but not consistent. Returns the goal state, or -1.
template <class Problem>
int runAStar(const Problem& p, int numStates, int start,
             std::vector<int>& parent) {
    std::vector<double> g(numStates, INF);
    parent.assign(numStates, -1);
    std::vector<HeapItem> open;
    std::vector<Edge> nbrs;
    HeapCmp cmp;
    long long order = 0;

    g[start] = 0.0;
    double h0 = p.h(start);
    HeapItem first = {h0, 0.0, h0, order++, start};
    open.push_back(first);

    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), cmp);
        HeapItem cur = open.back();
        open.pop_back();
        if (cur.g > g[cur.id]) continue;  // stale entry
        if (p.isGoal(cur.id)) return cur.id;

        nbrs.clear();
        p.neighbors(cur.id, nbrs);
        for (size_t i = 0; i < nbrs.size(); ++i) {
            int v = nbrs[i].to;
            double ng = cur.g + nbrs[i].cost;
            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = cur.id;
                double hv = p.h(v);
                HeapItem item = {ng + hv, ng, hv, order++, v};
                open.push_back(item);
                std::push_heap(open.begin(), open.end(), cmp);
            }
        }
    }
    return -1;
}

// Runs A* and converts the result into a PathNode list (start -> goal).
// nameOf(states, i) gives the label of the i-th state on the path.
// g is recomputed along the final path so it always matches the edges taken.
template <class Problem, class Namer>
PathNode* solve(const Problem& p, int numStates, int start, Namer nameOf) {
    std::vector<int> parent;
    int goal = runAStar(p, numStates, start, parent);
    if (goal < 0) return nullptr;

    std::vector<int> states;
    for (int s = goal; s != -1; s = parent[s]) states.push_back(s);
    std::reverse(states.begin(), states.end());

    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    double g = 0.0;
    for (size_t i = 0; i < states.size(); ++i) {
        if (i > 0) g += p.cost(states[i - 1], states[i]);
        PathNode* node = createNode(nameOf(states, i), g, p.h(states[i]));
        if (head == nullptr) head = node;
        else tail->next = node;
        tail = node;
    }
    return head;
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

bool validIndex(int i) { return i >= 0 && i < 100; }

int absInt(int x) { return x < 0 ? -x : x; }

// Grid heuristic: mode 1 = Manhattan, mode 2 = Chebyshev, otherwise 0.
double gridHeuristic(int dx, int dy, int mode) {
    dx = absInt(dx);
    dy = absInt(dy);
    if (mode == 1) return dx + dy;
    if (mode == 2) return std::max(dx, dy);
    return 0.0;
}

// Formats x with exactly 4 decimals using only <string> and <cmath>.
std::string fixed4(double x) {
    long long scaled = std::llround(x * 10000.0);
    std::string sign = scaled < 0 ? "-" : "";
    if (scaled < 0) scaled = -scaled;
    std::string frac = std::to_string(scaled % 10000);
    while (frac.size() < 4) frac = "0" + frac;
    return sign + std::to_string(scaled / 10000) + "." + frac;
}

// ---------------------------------------------------------------------------
// Task 1 - Mesh network with congestion penalty
// ---------------------------------------------------------------------------

struct MeshProblem {
    double (*w)[100];
    int n;  // active vertex count
    int goal;
    std::vector<int> degree;
    std::vector<double> minOut;  // cheapest outgoing effective edge per node
    double minInGoal;            // cheapest effective edge entering goal

    double cost(int u, int v) const { return w[u][v] + 0.1 * degree[v]; }

    // Any path from s != goal uses at least one edge leaving s and one edge
    // entering goal, so the larger of the two cheapest such edges never
    // overestimates the remaining cost.
    double h(int s) const {
        if (s == goal) return 0.0;
        return std::max(minOut[s], minInGoal);
    }

    bool isGoal(int s) const { return s == goal; }

    void neighbors(int u, std::vector<Edge>& out) const {
        for (int v = 0; v < n; ++v) {
            if (v != u && w[u][v] > 0) {
                Edge e = {v, cost(u, v)};
                out.push_back(e);
            }
        }
    }
};

// ---------------------------------------------------------------------------
// Task 2 - AUV navigation in 3D
// ---------------------------------------------------------------------------

struct AUVProblem {
    double (*w)[100];
    int (*c)[3];
    int goal;
    int mode;

    double cost(int u, int v) const {
        return w[u][v] * (1.0 + absInt(c[v][2] - c[u][2]) / 100.0);
    }

    double h(int s) const {
        double dx = absInt(c[s][0] - c[goal][0]);
        double dy = absInt(c[s][1] - c[goal][1]);
        double dz = absInt(c[s][2] - c[goal][2]);
        if (mode == 1) return dx + dy + dz;
        if (mode == 2) return std::sqrt(dx * dx + dy * dy + dz * dz);
        if (mode == 3) return std::max(dx, std::max(dy, dz));
        return 0.0;
    }

    bool isGoal(int s) const { return s == goal; }

    void neighbors(int u, std::vector<Edge>& out) const {
        for (int v = 0; v < 100; ++v) {
            if (v != u && w[u][v] > 0) {
                Edge e = {v, cost(u, v)};
                out.push_back(e);
            }
        }
    }
};

// ---------------------------------------------------------------------------
// Task 3 - Probabilistic pathfinding under hazard risk
// ---------------------------------------------------------------------------

struct RiskProblem {
    double (*dist)[100];
    double (*risk)[100];
    int (*c)[2];
    int goal;
    double lambda;
    int mode;

    double cost(int u, int v) const { return dist[u][v] + lambda * risk[u][v]; }

    double h(int s) const {
        double dx = absInt(c[s][0] - c[goal][0]);
        double dy = absInt(c[s][1] - c[goal][1]);
        if (mode == 1) return dx + dy;
        if (mode == 2) return std::sqrt(dx * dx + dy * dy);
        return 0.0;
    }

    bool isGoal(int s) const { return s == goal; }

    void neighbors(int u, std::vector<Edge>& out) const {
        for (int v = 0; v < 100; ++v) {
            if (v != u && dist[u][v] > 0) {
                Edge e = {v, cost(u, v)};
                out.push_back(e);
            }
        }
    }
};

// ---------------------------------------------------------------------------
// Task 4 - Game character on multi-terrain grid (8 directions)
// ---------------------------------------------------------------------------

const int DIR8_DX[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
const int DIR8_DY[8] = {0, 0, -1, 1, -1, 1, -1, 1};
const char* const DIR8_NAME[8] = {"Up", "Down", "Left", "Right",
                                  "Up-Left", "Up-Right", "Down-Left", "Down-Right"};

struct GameProblem {
    int (*grid)[100];
    int m, n;
    int gx, gy;
    int mode;

    bool passable(int x, int y) const {
        return x >= 0 && x < m && y >= 0 && y < n && grid[x][y] != 1;
    }

    double cost(int u, int v) const {
        int ux = u / n, uy = u % n, vx = v / n, vy = v % n;
        double base = (grid[vx][vy] == 2) ? 2.0 : 1.0;
        return (ux != vx && uy != vy) ? base * 1.5 : base;
    }

    double h(int s) const { return gridHeuristic(s / n - gx, s % n - gy, mode); }

    bool isGoal(int s) const { return s == gx * n + gy; }

    void neighbors(int u, std::vector<Edge>& out) const {
        int x = u / n, y = u % n;
        for (int d = 0; d < 8; ++d) {
            int dx = DIR8_DX[d], dy = DIR8_DY[d];
            int nx = x + dx, ny = y + dy;
            if (!passable(nx, ny)) continue;
            // Diagonal corner-cutting rule: both cardinal neighbours must be open.
            if (dx != 0 && dy != 0 && (grid[x + dx][y] == 1 || grid[x][y + dy] == 1)) continue;
            int v = nx * n + ny;
            Edge e = {v, cost(u, v)};
            out.push_back(e);
        }
    }
};

// ---------------------------------------------------------------------------
// Task 5 - PCB wire routing with bending penalty (4 directions)
// State = cell * 5 + prevDir, where prevDir 0..3 = Up/Down/Left/Right, 4 = none.
// ---------------------------------------------------------------------------

const int DIR4_DX[4] = {-1, 1, 0, 0};
const int DIR4_DY[4] = {0, 0, -1, 1};
const int NO_DIR = 4;
const int DIR_STATES = 5;
const double STEP_COST = 1.0;
const double BEND_PENALTY = 0.5;

struct PCBProblem {
    int (*grid)[100];
    int m, n;
    int ex, ey;
    int mode;

    bool passable(int x, int y) const {
        return x >= 0 && x < m && y >= 0 && y < n && grid[x][y] != 1;
    }

    double cost(int u, int v) const {
        int prevDir = u % DIR_STATES, dir = v % DIR_STATES;
        bool bend = prevDir != NO_DIR && prevDir != dir;
        return STEP_COST + (bend ? BEND_PENALTY : 0.0);
    }

    double h(int s) const {
        int cell = s / DIR_STATES;
        return gridHeuristic(cell / n - ex, cell % n - ey, mode);
    }

    bool isGoal(int s) const { return s / DIR_STATES == ex * n + ey; }

    void neighbors(int u, std::vector<Edge>& out) const {
        int cell = u / DIR_STATES;
        int x = cell / n, y = cell % n;
        for (int d = 0; d < 4; ++d) {
            int nx = x + DIR4_DX[d], ny = y + DIR4_DY[d];
            if (!passable(nx, ny)) continue;
            int v = (nx * n + ny) * DIR_STATES + d;
            Edge e = {v, cost(u, v)};
            out.push_back(e);
        }
    }
};

}  // namespace

// Task 1
PathNode* findMeshPath(double weightMatrix[100][100], int startNode, int goalNode) {
    if (!validIndex(startNode) || !validIndex(goalNode)) return nullptr;

    // Active vertex count: highest index touching any edge, plus start/goal.
    int n = std::max(startNode, goalNode) + 1;
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 100; ++j)
            if (weightMatrix[i][j] > 0) n = std::max(n, std::max(i, j) + 1);

    MeshProblem p;
    p.w = weightMatrix;
    p.n = n;
    p.goal = goalNode;

    p.degree.assign(n, 0);
    for (int v = 0; v < n; ++v)
        for (int u = 0; u < n; ++u)
            if (u != v && (weightMatrix[u][v] > 0 || weightMatrix[v][u] > 0)) ++p.degree[v];

    p.minOut.assign(n, INF);
    p.minInGoal = INF;
    for (int u = 0; u < n; ++u) {
        for (int v = 0; v < n; ++v) {
            if (u == v || weightMatrix[u][v] <= 0) continue;
            p.minOut[u] = std::min(p.minOut[u], p.cost(u, v));
            if (v == goalNode) p.minInGoal = std::min(p.minInGoal, p.cost(u, v));
        }
    }

    return solve(p, n, startNode, [](const std::vector<int>& states, size_t i) -> std::string {
        return std::to_string(states[i]);
    });
}

// Task 2
PathNode* findAUVPath(double weightMatrix[100][100], int coords[100][3], int startPoint, int goalPoint, int mode) {
    if (!validIndex(startPoint) || !validIndex(goalPoint)) return nullptr;

    AUVProblem p;
    p.w = weightMatrix;
    p.c = coords;
    p.goal = goalPoint;
    p.mode = mode;

    return solve(p, 100, startPoint, [](const std::vector<int>& states, size_t i) -> std::string {
        return std::to_string(states[i]);
    });
}

// Task 3
PathNode* findProbabilisticPath(double distMatrix[100][100], double riskMatrix[100][100], int coords[100][2], int startPoint, int goalPoint, double lambda, int mode) {
    if (!validIndex(startPoint) || !validIndex(goalPoint)) return nullptr;

    RiskProblem p;
    p.dist = distMatrix;
    p.risk = riskMatrix;
    p.c = coords;
    p.goal = goalPoint;
    p.lambda = lambda;
    p.mode = mode;

    // Names are generated in path order, so P_safe accumulates edge by edge.
    double pSafe = 1.0;
    return solve(p, 100, startPoint, [&](const std::vector<int>& states, size_t i) -> std::string {
        if (i > 0) pSafe *= 1.0 - riskMatrix[states[i - 1]][states[i]];
        return std::to_string(states[i]) + " (P_safe: " + fixed4(pSafe) + ")";
    });
}

// Task 4
PathNode* findGamePath(int mapGrid[100][100], int m, int n, int startX, int startY, int goalX, int goalY, int mode) {
    if (m <= 0 || n <= 0 || m > 100 || n > 100) return nullptr;

    GameProblem p;
    p.grid = mapGrid;
    p.m = m;
    p.n = n;
    p.gx = goalX;
    p.gy = goalY;
    p.mode = mode;
    if (!p.passable(startX, startY) || !p.passable(goalX, goalY)) return nullptr;

    return solve(p, m * n, startX * n + startY, [n](const std::vector<int>& states, size_t i) -> std::string {
        if (i == 0) return std::string("Start");
        int dx = states[i] / n - states[i - 1] / n;
        int dy = states[i] % n - states[i - 1] % n;
        for (int d = 0; d < 8; ++d)
            if (DIR8_DX[d] == dx && DIR8_DY[d] == dy) return std::string(DIR8_NAME[d]);
        return std::string("?");  // unreachable: every step is one of the 8 moves
    });
}

// Task 5
PathNode* findPCBPath(int pcbGrid[100][100], int m, int n, int startX, int startY, int exitX, int exitY, double weightMatrix[100][100], int mode) {
    if (m <= 0 || n <= 0 || m > 100 || n > 100) return nullptr;

    PCBProblem p;
    p.grid = pcbGrid;
    p.m = m;
    p.n = n;
    p.ex = exitX;
    p.ey = exitY;
    p.mode = mode;

    // Step 1: adjacency matrix of the grid graph (vertex u = x * n + y).
    // Only vertices < 100 fit in the matrix; the search itself works on the grid.
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 100; ++j) weightMatrix[i][j] = 0.0;
    for (int x = 0; x < m; ++x) {
        for (int y = 0; y < n; ++y) {
            int u = x * n + y;
            if (u >= 100 || !p.passable(x, y)) continue;
            for (int d = 0; d < 4; ++d) {
                int nx = x + DIR4_DX[d], ny = y + DIR4_DY[d];
                int v = nx * n + ny;
                if (p.passable(nx, ny) && v < 100) weightMatrix[u][v] = STEP_COST;
            }
        }
    }

    if (!p.passable(startX, startY) || !p.passable(exitX, exitY)) return nullptr;

    // Step 2: A* over (x, y, prevDir).
    int start = (startX * n + startY) * DIR_STATES + NO_DIR;
    return solve(p, m * n * DIR_STATES, start, [n](const std::vector<int>& states, size_t i) -> std::string {
        int cell = states[i] / DIR_STATES;
        return "(" + std::to_string(cell / n) + "," + std::to_string(cell % n) + ")";
    });
}
