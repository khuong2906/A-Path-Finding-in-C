#include "Algo.h"

#include <string>
#include <cmath>
#include <vector>
#include <algorithm>

// ---------------------------------------------------------------------------
// Task 1 - Mesh Network Packet Routing
// ---------------------------------------------------------------------------

PathNode* findMeshPath(double weightMatrix[100][100], int startNode, int goalNode) {
    const int N = 100;
    const double INF = 1e18;
    if (startNode < 0 || startNode >= N || goalNode < 0 || goalNode >= N) return nullptr;

    // degree(v) = out-degree of v (number of edges v -> j);
    // wMin = smallest edge weight in the graph.
    std::vector<int> degree(N, 0);
    double wMin = INF;
    for (int u = 0; u < N; ++u) {
        for (int v = 0; v < N; ++v) {
            if (weightMatrix[u][v] > 0) {
                ++degree[u];
                wMin = std::min(wMin, weightMatrix[u][v]);
            }
        }
    }
    if (wMin == INF) wMin = 0.0;

    // Reverse BFS from the goal: hops[u] = fewest edges from u to goal (-1 = unreachable).
    std::vector<int> hops(N, -1);
    std::vector<int> bfs;
    hops[goalNode] = 0;
    bfs.push_back(goalNode);
    for (size_t qi = 0; qi < bfs.size(); ++qi) {
        int v = bfs[qi];
        for (int u = 0; u < N; ++u) {
            if (u != v && hops[u] < 0 && weightMatrix[u][v] > 0) {
                hops[u] = hops[v] + 1;
                bfs.push_back(u);
            }
        }
    }
    if (hops[startNode] < 0) return nullptr;

    // A*: min-heap on f, ties -> smaller h, then insertion order.
    struct Item {
        double f, g, h;
        int order, id;
    };
    struct Cmp {
        bool operator()(const Item& a, const Item& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.h != b.h) return a.h > b.h;
            return a.order > b.order;
        }
    };

    std::vector<double> g(N, INF);
    std::vector<int> parent(N, -1);
    std::vector<bool> closed(N, false);
    std::vector<Item> open;
    int order = 0;

    double hStart = hops[startNode] * wMin;
    g[startNode] = 0.0;
    Item first = {hStart, 0.0, hStart, order++, startNode};
    open.push_back(first);

    bool found = false;
    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), Cmp());
        Item cur = open.back();
        open.pop_back();
        if (closed[cur.id]) continue;
        closed[cur.id] = true;
        if (cur.id == goalNode) {
            found = true;
            break;
        }
        for (int v = 0; v < N; ++v) {
            if (v == cur.id || closed[v] || hops[v] < 0 || weightMatrix[cur.id][v] <= 0) continue;
            double ng = cur.g + weightMatrix[cur.id][v] + 0.1 * degree[v];
            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = cur.id;
                double hv = hops[v] * wMin;
                Item next = {ng + hv, ng, hv, order++, v};
                open.push_back(next);
                std::push_heap(open.begin(), open.end(), Cmp());
            }
        }
    }
    if (!found) return nullptr;

    // Rebuild start -> goal as a linked list.
    std::vector<int> path;
    for (int s = goalNode; s != -1; s = parent[s]) path.push_back(s);
    std::reverse(path.begin(), path.end());

    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    for (size_t i = 0; i < path.size(); ++i) {
        PathNode* node = new PathNode;
        node->name = std::to_string(path[i]);
        node->g = g[path[i]];
        node->h = hops[path[i]] * wMin;
        node->f = node->g + node->h;
        node->pSafe = 0.0;
        node->next = nullptr;
        if (head == nullptr) head = node;
        else tail->next = node;
        tail = node;
    }
    return head;
}

// ---------------------------------------------------------------------------
// Task 2 - AUV Submarine Navigation in 3D Space
// ---------------------------------------------------------------------------

PathNode* findAUVPath(double weightMatrix[100][100], int coords[100][3], int startPoint, int goalPoint, int mode) {
    const int N = 100;
    const double INF = 1e18;
    if (startPoint < 0 || startPoint >= N || goalPoint < 0 || goalPoint >= N) return nullptr;

    // Heuristic: 1 = Manhattan, 2 = Euclidean, 3 = Chebyshev (3D); anything else = 0.
    std::vector<double> hv(N, 0.0);
    for (int s = 0; s < N; ++s) {
        double dx = std::fabs((double)coords[s][0] - coords[goalPoint][0]);
        double dy = std::fabs((double)coords[s][1] - coords[goalPoint][1]);
        double dz = std::fabs((double)coords[s][2] - coords[goalPoint][2]);
        if (mode == 1) hv[s] = dx + dy + dz;
        else if (mode == 2) hv[s] = std::sqrt(dx * dx + dy * dy + dz * dz);
        else if (mode == 3) hv[s] = std::max(dx, std::max(dy, dz));
    }

    // A*: min-heap on f, ties -> smaller h, then insertion order.
    struct Item {
        double f, g, h;
        int order, id;
    };
    struct Cmp {
        bool operator()(const Item& a, const Item& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.h != b.h) return a.h > b.h;
            return a.order > b.order;
        }
    };

    std::vector<double> g(N, INF);
    std::vector<int> parent(N, -1);
    std::vector<bool> closed(N, false);
    std::vector<Item> open;
    int order = 0;

    g[startPoint] = 0.0;
    Item first = {hv[startPoint], 0.0, hv[startPoint], order++, startPoint};
    open.push_back(first);

    bool found = false;
    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), Cmp());
        Item cur = open.back();
        open.pop_back();
        if (closed[cur.id]) continue;
        closed[cur.id] = true;
        if (cur.id == goalPoint) {
            found = true;
            break;
        }
        int u = cur.id;
        for (int v = 0; v < N; ++v) {
            if (v == u || closed[v] || weightMatrix[u][v] <= 0) continue;
            double dz = std::fabs((double)coords[v][2] - coords[u][2]);
            double ng = cur.g + weightMatrix[u][v] * (1.0 + dz / 100.0);
            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = u;
                Item next = {ng + hv[v], ng, hv[v], order++, v};
                open.push_back(next);
                std::push_heap(open.begin(), open.end(), Cmp());
            }
        }
    }
    if (!found) return nullptr;

    // Rebuild start -> goal as a linked list.
    std::vector<int> path;
    for (int s = goalPoint; s != -1; s = parent[s]) path.push_back(s);
    std::reverse(path.begin(), path.end());

    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    for (size_t i = 0; i < path.size(); ++i) {
        PathNode* node = new PathNode;
        node->name = "(" + std::to_string(coords[path[i]][0]) + "," +
                     std::to_string(coords[path[i]][1]) + "," +
                     std::to_string(coords[path[i]][2]) + ")";
        node->g = g[path[i]];
        node->h = hv[path[i]];
        node->f = node->g + node->h;
        node->pSafe = 0.0;
        node->next = nullptr;
        if (head == nullptr) head = node;
        else tail->next = node;
        tail = node;
    }
    return head;
}

// ---------------------------------------------------------------------------
// Task 3 - Probabilistic Pathfinding under Hazard Risk
// ---------------------------------------------------------------------------

PathNode* findProbabilisticPath(double distMatrix[100][100], double riskMatrix[100][100], int coords[100][2], int startPoint, int goalPoint, double lambda, int mode) {
    const int N = 100;
    const double INF = 1e18;
    if (startPoint < 0 || startPoint >= N || goalPoint < 0 || goalPoint >= N) return nullptr;

    // Heuristic: 1 = Manhattan, 2 = Euclidean, 3 = Chebyshev (2D); anything else = 0.
    std::vector<double> hv(N, 0.0);
    for (int s = 0; s < N; ++s) {
        double dx = std::fabs((double)coords[s][0] - coords[goalPoint][0]);
        double dy = std::fabs((double)coords[s][1] - coords[goalPoint][1]);
        if (mode == 1) hv[s] = dx + dy;
        else if (mode == 2) hv[s] = std::sqrt(dx * dx + dy * dy);
        else if (mode == 3) hv[s] = std::max(dx, dy);
    }

    // A*: min-heap on f, ties -> smaller h, then insertion order.
    struct Item {
        double f, g, h;
        int order, id;
    };
    struct Cmp {
        bool operator()(const Item& a, const Item& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.h != b.h) return a.h > b.h;
            return a.order > b.order;
        }
    };

    std::vector<double> g(N, INF);
    std::vector<int> parent(N, -1);
    std::vector<bool> closed(N, false);
    std::vector<Item> open;
    int order = 0;

    g[startPoint] = 0.0;
    Item first = {hv[startPoint], 0.0, hv[startPoint], order++, startPoint};
    open.push_back(first);

    bool found = false;
    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), Cmp());
        Item cur = open.back();
        open.pop_back();
        if (closed[cur.id]) continue;
        closed[cur.id] = true;
        if (cur.id == goalPoint) {
            found = true;
            break;
        }
        int u = cur.id;
        for (int v = 0; v < N; ++v) {
            if (v == u || closed[v] || distMatrix[u][v] <= 0) continue;
            double ng = cur.g + distMatrix[u][v] + lambda * riskMatrix[u][v];
            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = u;
                Item next = {ng + hv[v], ng, hv[v], order++, v};
                open.push_back(next);
                std::push_heap(open.begin(), open.end(), Cmp());
            }
        }
    }
    if (!found) return nullptr;

    // Rebuild start -> goal as a linked list; pSafe = product of (1 - risk) so far.
    std::vector<int> path;
    for (int s = goalPoint; s != -1; s = parent[s]) path.push_back(s);
    std::reverse(path.begin(), path.end());

    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    double pSafe = 1.0;
    for (size_t i = 0; i < path.size(); ++i) {
        int s = path[i];
        if (i > 0) pSafe *= 1.0 - riskMatrix[path[i - 1]][s];
        PathNode* node = new PathNode;
        node->name = "(" + std::to_string(coords[s][0]) + "," + std::to_string(coords[s][1]) + ")";
        node->g = g[s];
        node->h = hv[s];
        node->f = node->g + node->h;
        node->pSafe = pSafe;
        node->next = nullptr;
        if (head == nullptr) head = node;
        else tail->next = node;
        tail = node;
    }
    return head;
}

// ---------------------------------------------------------------------------
// Task 4 - Game Character Navigation with Multi-Terrain Obstacles
// ---------------------------------------------------------------------------

PathNode* findGamePath(int mapGrid[100][100], int m, int n, int startX, int startY, int goalX, int goalY, int mode) {
    const double INF = 1e18;
    if (m < 1 || m > 100 || n < 1 || n > 100) return nullptr;
    if (startX < 0 || startX >= m || startY < 0 || startY >= n) return nullptr;
    if (goalX < 0 || goalX >= m || goalY < 0 || goalY >= n) return nullptr;
    if (mapGrid[startX][startY] == 1 || mapGrid[goalX][goalY] == 1) return nullptr;

    // x = row (Down = x+1), y = column (Right = y+1).
    const int DX[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int DY[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    const char* const DNAME[8] = {"Up", "Down", "Left", "Right",
                                  "Up-Left", "Up-Right", "Down-Left", "Down-Right"};

    const int S = m * n;
    // Heuristic: 1 = Manhattan, 2 = Chebyshev, 3 = Euclidean; anything else = 0.
    std::vector<double> hv(S, 0.0);
    for (int s = 0; s < S; ++s) {
        double dx = std::fabs((double)(s / n) - goalX);
        double dy = std::fabs((double)(s % n) - goalY);
        if (mode == 1) hv[s] = dx + dy;
        else if (mode == 2) hv[s] = std::max(dx, dy);
        else if (mode == 3) hv[s] = std::sqrt(dx * dx + dy * dy);
    }

    // A*: min-heap on f, ties -> smaller h, then insertion order.
    struct Item {
        double f, g, h;
        int order, id;
    };
    struct Cmp {
        bool operator()(const Item& a, const Item& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.h != b.h) return a.h > b.h;
            return a.order > b.order;
        }
    };

    std::vector<double> g(S, INF);
    std::vector<int> parent(S, -1);
    std::vector<int> moveDir(S, -1);
    std::vector<bool> closed(S, false);
    std::vector<Item> open;
    int order = 0;

    int start = startX * n + startY;
    int goal = goalX * n + goalY;
    g[start] = 0.0;
    Item first = {hv[start], 0.0, hv[start], order++, start};
    open.push_back(first);

    bool found = false;
    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), Cmp());
        Item cur = open.back();
        open.pop_back();
        if (closed[cur.id]) continue;
        closed[cur.id] = true;
        if (cur.id == goal) {
            found = true;
            break;
        }
        int x = cur.id / n, y = cur.id % n;
        for (int d = 0; d < 8; ++d) {
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || nx >= m || ny < 0 || ny >= n || mapGrid[nx][ny] == 1) continue;
            bool diagonal = DX[d] != 0 && DY[d] != 0;
            // No corner cutting: both orthogonal cells beside a diagonal move must be open.
            if (diagonal && (mapGrid[x + DX[d]][y] == 1 || mapGrid[x][y + DY[d]] == 1)) continue;
            int v = nx * n + ny;
            if (closed[v]) continue;
            double step = (mapGrid[nx][ny] == 2) ? 2.0 : 1.0;
            if (diagonal) step *= 1.5;
            double ng = cur.g + step;
            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = cur.id;
                moveDir[v] = d;
                Item next = {ng + hv[v], ng, hv[v], order++, v};
                open.push_back(next);
                std::push_heap(open.begin(), open.end(), Cmp());
            }
        }
    }
    if (!found) return nullptr;

    // Rebuild the moves start -> goal (the start cell itself is not listed).
    std::vector<int> path;
    for (int s = goal; s != start; s = parent[s]) path.push_back(s);
    std::reverse(path.begin(), path.end());

    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    for (size_t i = 0; i < path.size(); ++i) {
        int s = path[i];
        PathNode* node = new PathNode;
        node->name = DNAME[moveDir[s]];
        node->g = g[s];
        node->h = hv[s];
        node->f = node->g + node->h;
        node->pSafe = 0.0;
        node->next = nullptr;
        if (head == nullptr) head = node;
        else tail->next = node;
        tail = node;
    }
    return head;
}

// ---------------------------------------------------------------------------
// Task 5 - VLSI PCB Wire Routing
// ---------------------------------------------------------------------------

PathNode* findPCBPath(int pcbGrid[100][100], int m, int n, int startX, int startY, int exitX, int exitY, double weightMatrix[100][100], int mode) {
    const double INF = 1e18;

    // 8 directions; x = row, y = column. Straight = 1, diagonal = 1.5, +0.5 on a direction change.
    const int DX[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int DY[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    // weightMatrix: zero it, then 1 (straight) / 1.5 (diagonal) between neighbouring
    // open cells, vertex u = x*n + y (only vertices < 100 fit).
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 100; ++j) weightMatrix[i][j] = 0.0;
    if (m < 1 || m > 100 || n < 1 || n > 100) return nullptr;
    for (int x = 0; x < m; ++x) {
        for (int y = 0; y < n; ++y) {
            int u = x * n + y;
            if (u >= 100 || pcbGrid[x][y] == 1) continue;
            for (int d = 0; d < 8; ++d) {
                int nx = x + DX[d], ny = y + DY[d];
                if (nx < 0 || nx >= m || ny < 0 || ny >= n || pcbGrid[nx][ny] == 1) continue;
                int v = nx * n + ny;
                if (v >= 100) continue;
                weightMatrix[u][v] = (DX[d] != 0 && DY[d] != 0) ? 1.5 : 1.0;
            }
        }
    }

    if (startX < 0 || startX >= m || startY < 0 || startY >= n) return nullptr;
    if (exitX < 0 || exitX >= m || exitY < 0 || exitY >= n) return nullptr;
    if (pcbGrid[startX][startY] == 1 || pcbGrid[exitX][exitY] == 1) return nullptr;

    const int C = m * n;
    // Heuristic: 1 = Manhattan, 2 = Chebyshev, 3 = Euclidean; anything else = 0.
    std::vector<double> hv(C, 0.0);
    for (int s = 0; s < C; ++s) {
        double dx = std::fabs((double)(s / n) - exitX);
        double dy = std::fabs((double)(s % n) - exitY);
        if (mode == 1) hv[s] = dx + dy;
        else if (mode == 2) hv[s] = std::max(dx, dy);
        else if (mode == 3) hv[s] = std::sqrt(dx * dx + dy * dy);
    }

    // Search state = cell * 9 + direction of the move into it (8 = no move yet).
    struct Item {
        double f, g, h;
        int order, id;
    };
    struct Cmp {
        bool operator()(const Item& a, const Item& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.h != b.h) return a.h > b.h;
            return a.order > b.order;
        }
    };

    const int S = C * 9;
    std::vector<double> g(S, INF);
    std::vector<int> parent(S, -1);
    std::vector<bool> closed(S, false);
    std::vector<Item> open;
    int order = 0;

    int startCell = startX * n + startY;
    int exitCell = exitX * n + exitY;
    int start = startCell * 9 + 8;
    g[start] = 0.0;
    Item first = {hv[startCell], 0.0, hv[startCell], order++, start};
    open.push_back(first);

    int goal = -1;
    while (!open.empty()) {
        std::pop_heap(open.begin(), open.end(), Cmp());
        Item cur = open.back();
        open.pop_back();
        if (closed[cur.id]) continue;
        closed[cur.id] = true;
        int cell = cur.id / 9, prevDir = cur.id % 9;
        if (cell == exitCell) {
            goal = cur.id;
            break;
        }
        int x = cell / n, y = cell % n;
        for (int d = 0; d < 8; ++d) {
            int nx = x + DX[d], ny = y + DY[d];
            if (nx < 0 || nx >= m || ny < 0 || ny >= n || pcbGrid[nx][ny] == 1) continue;
            bool diagonal = DX[d] != 0 && DY[d] != 0;
            int ncell = nx * n + ny;
            int v = ncell * 9 + d;
            if (closed[v]) continue;
            double step = diagonal ? 1.5 : 1.0;
            if (prevDir != 8 && prevDir != d) step += 0.5;
            double ng = cur.g + step;
            if (ng < g[v]) {
                g[v] = ng;
                parent[v] = cur.id;
                Item next = {ng + hv[ncell], ng, hv[ncell], order++, v};
                open.push_back(next);
                std::push_heap(open.begin(), open.end(), Cmp());
            }
        }
    }
    if (goal < 0) return nullptr;

    // Rebuild start -> exit as a linked list.
    std::vector<int> path;
    for (int s = goal; s != -1; s = parent[s]) path.push_back(s);
    std::reverse(path.begin(), path.end());

    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    for (size_t i = 0; i < path.size(); ++i) {
        int cell = path[i] / 9;
        PathNode* node = new PathNode;
        node->name = "(" + std::to_string(cell / n) + ", " + std::to_string(cell % n) + ")";
        node->g = g[path[i]];
        node->h = hv[cell];
        node->f = node->g + node->h;
        node->pSafe = 0.0;
        node->next = nullptr;
        if (head == nullptr) head = node;
        else tail->next = node;
        tail = node;
    }
    return head;
}
