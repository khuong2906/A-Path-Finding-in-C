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
