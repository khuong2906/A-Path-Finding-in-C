#include <string>
#include <cmath>
#include <vector>
#include <algorithm>

struct PathNode {
    std::string name;
    double f;
    double g;
    double h;
    double pSafe;
    PathNode* next;
};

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
