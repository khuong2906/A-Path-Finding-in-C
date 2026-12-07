#include <string>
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
