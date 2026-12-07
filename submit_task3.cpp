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
