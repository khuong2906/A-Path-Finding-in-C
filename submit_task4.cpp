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
