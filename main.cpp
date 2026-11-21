// Local test suite only -- NOT submitted. The LMS CodeRunner supplies its own printPath.
#include <iostream>
#include <string>
#include <cmath>

#include "PathNode.h"
#include "Algo.h"

void printPath(PathNode* head) {
    if (head == nullptr) {
        std::cout << "No path" << std::endl;
        return;
    }
    for (PathNode* p = head; p != nullptr; p = p->next) {
        std::cout << p->name << " (g=" << p->g << ", h=" << p->h << ", f=" << p->f << ")";
        if (p->next != nullptr) std::cout << " -> ";
    }
    std::cout << std::endl;
}

// ---------------------------------------------------------------------------
// Tiny test harness
// ---------------------------------------------------------------------------

static int passCount = 0;
static int failCount = 0;

static void check(bool ok, const std::string& what) {
    if (ok) ++passCount;
    else ++failCount;
    std::cout << (ok ? "  [PASS] " : "  [FAIL] ") << what << std::endl;
}

static void section(const std::string& title) {
    std::cout << "\n==================== " << title << " ====================" << std::endl;
}

static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

static int length(PathNode* p) {
    int k = 0;
    for (; p != nullptr; p = p->next) ++k;
    return k;
}

static PathNode* lastNode(PathNode* p) {
    while (p != nullptr && p->next != nullptr) p = p->next;
    return p;
}

static double finalG(PathNode* p) {
    PathNode* last = lastNode(p);
    return last != nullptr ? last->g : -1.0;
}

// Node names joined with " > ", e.g. "0 > 1 > 2".
static std::string names(PathNode* p) {
    std::string s;
    for (; p != nullptr; p = p->next) {
        if (!s.empty()) s += " > ";
        s += p->name;
    }
    return s;
}

// Prints the label and the path; returns the path so it can be checked and freed.
static PathNode* show(const std::string& label, PathNode* p) {
    std::cout << label << "\n  ";
    printPath(p);
    return p;
}

// Invariants every returned path must satisfy.
static void checkWellFormed(PathNode* p, const std::string& id) {
    bool ok = p != nullptr && near(p->g, 0.0);
    double prevG = 0.0;
    for (PathNode* q = p; ok && q != nullptr; q = q->next) {
        ok = near(q->f, q->g + q->h) && q->g >= prevG - 1e-9;
        prevG = q->g;
    }
    ok = ok && near(lastNode(p)->h, 0.0);
    check(ok, id + " well-formed: g(start)=0, g non-decreasing, f=g+h, h(goal)=0");
}

static void checkSingleNode(PathNode* p, const std::string& id, const std::string& expectedName) {
    check(length(p) == 1 && p->name == expectedName && near(p->g, 0.0) && near(p->f, 0.0),
          id + " single node \"" + expectedName + "\" with g=0, f=0");
}

// ---------------------------------------------------------------------------
// Shared test data (static: 100x100 arrays are too large for the stack)
// ---------------------------------------------------------------------------

static double W[100][100];
static double R[100][100];
static int C3[100][3];
static int C2[100][2];
static int G[100][100];

static void resetAll() {
    for (int i = 0; i < 100; ++i) {
        for (int j = 0; j < 100; ++j) {
            W[i][j] = 0.0;
            R[i][j] = 0.0;
            G[i][j] = 0;
        }
        C3[i][0] = C3[i][1] = C3[i][2] = 0;
        C2[i][0] = C2[i][1] = 0;
    }
}

static void edge(double M[100][100], int u, int v, double w) { M[u][v] = M[v][u] = w; }

static void coord3(int i, int x, int y, int z) { C3[i][0] = x; C3[i][1] = y; C3[i][2] = z; }

static void coord2(int i, int x, int y) { C2[i][0] = x; C2[i][1] = y; }

// ---------------------------------------------------------------------------
// Task 1 - findMeshPath
// ---------------------------------------------------------------------------

static void testMesh() {
    section("Task 1: findMeshPath");
    PathNode* p;

    // Triangle: degrees are all 2, so each edge costs w + 0.2.
    resetAll();
    edge(W, 0, 1, 1); edge(W, 1, 2, 2); edge(W, 0, 2, 5);
    p = show("T1.1 triangle 0->2 (0-1:1, 1-2:2, 0-2:5)", findMeshPath(W, 0, 2));
    checkWellFormed(p, "T1.1");
    check(names(p) == "0 > 1 > 2", "T1.1 route 0 > 1 > 2");
    check(near(finalG(p), 3.4), "T1.1 cost (1+0.2) + (2+0.2) = 3.4 beats direct 5.2");
    check(near(p->h, 2.2), "T1.1 h(0) = max(cheapest out of 0 = 1.2, cheapest into goal = 2.2)");
    freePath(p);

    // Congestion: two routes with equal raw weight, but node 1 is a hub (degree 5).
    resetAll();
    edge(W, 0, 1, 1); edge(W, 1, 3, 1); edge(W, 0, 2, 1); edge(W, 2, 3, 1);
    edge(W, 1, 4, 10); edge(W, 1, 5, 10); edge(W, 1, 6, 10);
    p = show("T1.2 congestion: hub node 1 (degree 5) vs quiet node 2 (degree 2)", findMeshPath(W, 0, 3));
    checkWellFormed(p, "T1.2");
    check(names(p) == "0 > 2 > 3", "T1.2 avoids hub: route 0 > 2 > 3");
    check(near(finalG(p), 2.4), "T1.2 cost 1.2 + 1.2 = 2.4 (via hub would be 1.5 + 1.2 = 2.7)");
    freePath(p);

    // Directed edges: 0->1->2 only.
    resetAll();
    W[0][1] = 1; W[1][2] = 1;
    p = show("T1.3 directed chain 0->1->2", findMeshPath(W, 0, 2));
    checkWellFormed(p, "T1.3");
    check(names(p) == "0 > 1 > 2" && near(finalG(p), 2.3), "T1.3 cost (1+0.2) + (1+0.1) = 2.3");
    freePath(p);
    p = show("T1.4 directed chain, reverse direction 2->0", findMeshPath(W, 2, 0));
    check(p == nullptr, "T1.4 edges are one-way: nullptr");
    freePath(p);

    // start == goal
    resetAll();
    edge(W, 0, 1, 1); edge(W, 1, 2, 2);
    p = show("T1.5 start == goal (1 -> 1)", findMeshPath(W, 1, 1));
    checkSingleNode(p, "T1.5", "1");
    freePath(p);

    // Disconnected components {0,1} and {2,3}
    resetAll();
    edge(W, 0, 1, 1); edge(W, 2, 3, 1);
    p = show("T1.6 disconnected graph {0,1} / {2,3}, 0 -> 3", findMeshPath(W, 0, 3));
    check(p == nullptr, "T1.6 disconnected: nullptr");
    freePath(p);
    p = show("T1.7 goal 50 has no edges at all", findMeshPath(W, 0, 50));
    check(p == nullptr, "T1.7 isolated goal: nullptr");
    freePath(p);
    check(findMeshPath(W, -1, 1) == nullptr && findMeshPath(W, 0, 100) == nullptr,
          "T1.8 out-of-range indices (-1, 100): nullptr");
}

// ---------------------------------------------------------------------------
// Task 2 - findAUVPath
// ---------------------------------------------------------------------------

// 0 (0,0,0) --6-- 1 (4,3,50) --6-- 3 (8,6,0)
// 0         --7-- 2 (4,3,0)  --7-- 3
// 0 ---------------20--------------- 3
// Via 1: raw 12, but 6*1.5 + 6*1.5 = 18 after depth penalty. Via 2: 14. Direct: 20.
static void buildAUVGraph(int depthOfNode1) {
    resetAll();
    coord3(0, 0, 0, 0); coord3(1, 4, 3, depthOfNode1); coord3(2, 4, 3, 0); coord3(3, 8, 6, 0);
    edge(W, 0, 1, 6); edge(W, 1, 3, 6); edge(W, 0, 2, 7); edge(W, 2, 3, 7); edge(W, 0, 3, 20);
}

static void testAUV() {
    section("Task 2: findAUVPath");
    PathNode* p;

    const char* modeName[4] = {"", "Manhattan", "Euclidean", "Chebyshev"};
    const double expectedH0[4] = {0, 14, 10, 8};  // (dx,dy,dz) = (8,6,0)
    for (int mode = 1; mode <= 3; ++mode) {
        buildAUVGraph(50);
        std::string id = "T2." + std::to_string(mode);
        p = show(id + " mode " + std::to_string(mode) + " (" + modeName[mode] + "), 0 -> 3",
                 findAUVPath(W, C3, 0, 3, mode));
        checkWellFormed(p, id);
        check(names(p) == "0 > 2 > 3" && near(finalG(p), 14.0),
              id + " depth penalty makes shallow route 0 > 2 > 3 (14) beat 0 > 1 > 3 (18)");
        check(near(p->h, expectedH0[mode]), id + " h(start) = " + std::to_string((int)expectedH0[mode]));
        freePath(p);
    }

    buildAUVGraph(0);
    p = show("T2.4 same graph with node 1 flattened to depth 0 (mode 2)", findAUVPath(W, C3, 0, 3, 2));
    checkWellFormed(p, "T2.4");
    check(names(p) == "0 > 1 > 3" && near(finalG(p), 12.0), "T2.4 no depth change: route 0 > 1 > 3 (12)");
    freePath(p);

    buildAUVGraph(50);
    p = show("T2.5 start == goal (2 -> 2)", findAUVPath(W, C3, 2, 2, 2));
    checkSingleNode(p, "T2.5", "2");
    freePath(p);

    resetAll();
    edge(W, 0, 1, 5);
    p = show("T2.6 unreachable station 3", findAUVPath(W, C3, 0, 3, 2));
    check(p == nullptr, "T2.6 unreachable: nullptr");
    freePath(p);
}

// ---------------------------------------------------------------------------
// Task 3 - findProbabilisticPath
// ---------------------------------------------------------------------------

// Short/risky: 0-1-3, dist 2+2, risk 0.4 each  -> cost 4 + 0.8*lambda, P_safe 0.36
// Long/safe:   0-2-3, dist 3+3, risk 0.05 each -> cost 6 + 0.1*lambda, P_safe 0.9025
// Break-even at lambda = 2/0.7 ~ 2.857.
static void buildRiskGraph() {
    resetAll();
    edge(W, 0, 1, 2); edge(R, 0, 1, 0.4);
    edge(W, 1, 3, 2); edge(R, 1, 3, 0.4);
    edge(W, 0, 2, 3); edge(R, 0, 2, 0.05);
    edge(W, 2, 3, 3); edge(R, 2, 3, 0.05);
    coord2(0, 0, 0); coord2(1, 1, 1); coord2(2, 1, -1); coord2(3, 2, 0);
}

static void testRisk() {
    section("Task 3: findProbabilisticPath");
    PathNode* p;
    const std::string riskyRoute = "0 (P_safe: 1.0000) > 1 (P_safe: 0.6000) > 3 (P_safe: 0.3600)";
    const std::string safeRoute = "0 (P_safe: 1.0000) > 2 (P_safe: 0.9500) > 3 (P_safe: 0.9025)";

    buildRiskGraph();
    p = show("T3.1 small lambda = 1 (mode 2 Euclidean)", findProbabilisticPath(W, R, C2, 0, 3, 1.0, 2));
    checkWellFormed(p, "T3.1");
    check(names(p) == riskyRoute, "T3.1 short/risky route, P_safe 1 -> 0.6 -> 0.36");
    check(near(finalG(p), 4.8), "T3.1 cost 4 + 0.8*1 = 4.8 (safe route would be 6.1)");
    freePath(p);

    p = show("T3.2 large lambda = 10 (mode 1 Manhattan)", findProbabilisticPath(W, R, C2, 0, 3, 10.0, 1));
    checkWellFormed(p, "T3.2");
    check(names(p) == safeRoute, "T3.2 long/safe route, P_safe 1 -> 0.95 -> 0.9025");
    check(near(finalG(p), 7.0), "T3.2 cost 6 + 0.1*10 = 7 (risky route would be 12)");
    freePath(p);

    p = show("T3.3 lambda = 0 (pure distance)", findProbabilisticPath(W, R, C2, 0, 3, 0.0, 2));
    checkWellFormed(p, "T3.3");
    check(names(p) == riskyRoute && near(finalG(p), 4.0), "T3.3 risk ignored: shortest distance 4");
    freePath(p);

    p = show("T3.4 start == goal (3 -> 3)", findProbabilisticPath(W, R, C2, 3, 3, 1.0, 2));
    checkSingleNode(p, "T3.4", "3 (P_safe: 1.0000)");
    freePath(p);

    resetAll();
    R[0][3] = R[3][0] = 0.1;  // risk without a distance entry is not an edge
    p = show("T3.5 only a risk entry 0-3, no distance edge", findProbabilisticPath(W, R, C2, 0, 3, 1.0, 2));
    check(p == nullptr, "T3.5 unreachable: nullptr");
    freePath(p);
}

// ---------------------------------------------------------------------------
// Task 4 - findGamePath
// ---------------------------------------------------------------------------

static void testGame() {
    section("Task 4: findGamePath");
    PathNode* p;

    resetAll();
    p = show("T4.1 open 3x3, (0,0) -> (2,2), mode 2 Chebyshev", findGamePath(G, 3, 3, 0, 0, 2, 2, 2));
    checkWellFormed(p, "T4.1");
    check(names(p) == "Start > Down-Right > Down-Right" && near(finalG(p), 3.0), "T4.1 two diagonals, cost 1.5 + 1.5 = 3");
    check(near(p->h, 2.0), "T4.1 h(start) Chebyshev = 2");
    freePath(p);

    p = show("T4.2 open 3x3, mode 1 Manhattan", findGamePath(G, 3, 3, 0, 0, 2, 2, 1));
    checkWellFormed(p, "T4.2");
    check(near(finalG(p), 3.0) && near(p->h, 4.0), "T4.2 cost 3, h(start) Manhattan = 4");
    freePath(p);

    resetAll();
    G[1][1] = 2;
    p = show("T4.3 swamp at centre (1,1), (0,0) -> (2,2), mode 2", findGamePath(G, 3, 3, 0, 0, 2, 2, 2));
    checkWellFormed(p, "T4.3");
    check(near(finalG(p), 3.5), "T4.3 avoids swamp: 1 + 1.5 + 1 = 3.5 (through swamp: 3 + 1.5 = 4.5)");
    freePath(p);

    resetAll();
    G[0][1] = 2;
    p = show("T4.4 1x3 corridor [0 2 0], forced through swamp", findGamePath(G, 1, 3, 0, 0, 0, 2, 1));
    checkWellFormed(p, "T4.4");
    check(names(p) == "Start > Right > Right" && near(finalG(p), 3.0), "T4.4 swamp cell costs 2: 2 + 1 = 3");
    freePath(p);

    resetAll();
    G[1][1] = 1; G[1][2] = 1;
    p = show("T4.5 4x4 with wall at (1,1),(1,2), (0,0) -> (3,3), mode 2", findGamePath(G, 4, 4, 0, 0, 3, 3, 2));
    checkWellFormed(p, "T4.5");
    check(near(finalG(p), 5.5), "T4.5 detour around wall costs 5.5");
    freePath(p);

    // Diagonal corner-cutting rule
    resetAll();
    p = show("T4.6 control: open 2x2, (0,0) -> (1,1)", findGamePath(G, 2, 2, 0, 0, 1, 1, 2));
    check(names(p) == "Start > Down-Right" && near(finalG(p), 1.5), "T4.6 diagonal allowed when both cardinals are open");
    freePath(p);

    resetAll();
    G[0][1] = 1;
    p = show("T4.7 obstacle at (0,1) only", findGamePath(G, 2, 2, 0, 0, 1, 1, 2));
    checkWellFormed(p, "T4.7");
    check(names(p) == "Start > Down > Right" && near(finalG(p), 2.0), "T4.7 diagonal blocked by one cardinal obstacle -> Down, Right");
    freePath(p);

    resetAll();
    G[1][0] = 1;
    p = show("T4.8 obstacle at (1,0) only", findGamePath(G, 2, 2, 0, 0, 1, 1, 2));
    checkWellFormed(p, "T4.8");
    check(names(p) == "Start > Right > Down" && near(finalG(p), 2.0), "T4.8 diagonal blocked by one cardinal obstacle -> Right, Down");
    freePath(p);

    resetAll();
    G[0][1] = 1;
    p = show("T4.9 Up-Left from (1,1) to (0,0) with obstacle at (0,1)", findGamePath(G, 2, 2, 1, 1, 0, 0, 2));
    check(names(p) == "Start > Left > Up" && near(finalG(p), 2.0), "T4.9 rule also applies to Up-Left");
    freePath(p);

    resetAll();
    G[0][1] = 1; G[1][0] = 1;
    p = show("T4.10 both cardinals blocked, only a diagonal squeeze remains", findGamePath(G, 2, 2, 0, 0, 1, 1, 2));
    check(p == nullptr, "T4.10 cannot squeeze between two obstacles: nullptr");
    freePath(p);

    // Edge cases
    resetAll();
    p = show("T4.11 start == goal (1,1)", findGamePath(G, 3, 3, 1, 1, 1, 1, 1));
    checkSingleNode(p, "T4.11", "Start");
    freePath(p);

    resetAll();
    G[1][0] = G[1][1] = G[1][2] = 1;
    p = show("T4.12 full wall on row 1 of a 3x3", findGamePath(G, 3, 3, 0, 0, 2, 2, 2));
    check(p == nullptr, "T4.12 unreachable: nullptr");
    freePath(p);

    check(findGamePath(G, 3, 3, 1, 1, 0, 0, 2) == nullptr, "T4.13 start on obstacle: nullptr");
    check(findGamePath(G, 3, 3, 0, 0, 3, 3, 2) == nullptr, "T4.14 goal out of bounds: nullptr");
}

// ---------------------------------------------------------------------------
// Task 5 - findPCBPath
// ---------------------------------------------------------------------------

// Number of direction changes along a path whose names are "(x,y)".
static int countTurns(PathNode* p) {
    int turns = 0, prevDx = 0, prevDy = 0;
    bool havePrev = false;
    for (; p != nullptr && p->next != nullptr; p = p->next) {
        const std::string& a = p->name;
        const std::string& b = p->next->name;
        int ax = std::stoi(a.substr(1)), ay = std::stoi(a.substr(a.find(',') + 1));
        int bx = std::stoi(b.substr(1)), by = std::stoi(b.substr(b.find(',') + 1));
        int dx = bx - ax, dy = by - ay;
        if (havePrev && (dx != prevDx || dy != prevDy)) ++turns;
        prevDx = dx; prevDy = dy; havePrev = true;
    }
    return turns;
}

static void printMatrixSlice(int size) {
    std::cout << "  weightMatrix[0.." << size - 1 << "][0.." << size - 1 << "]:" << std::endl;
    std::cout << "       ";
    for (int j = 0; j < size; ++j) std::cout << j << " ";
    std::cout << std::endl;
    for (int i = 0; i < size; ++i) {
        std::cout << "    " << i << ": ";
        for (int j = 0; j < size; ++j) std::cout << W[i][j] << " ";
        std::cout << std::endl;
    }
}

static void testPCB() {
    section("Task 5: findPCBPath");
    PathNode* p;

    resetAll();
    p = show("T5.1 open 3x3, (0,0) -> (2,2), mode 1 Manhattan", findPCBPath(G, 3, 3, 0, 0, 2, 2, W, 1));
    checkWellFormed(p, "T5.1");
    check(length(p) == 5 && near(finalG(p), 4.5), "T5.1 4 steps + 1 bend = 4.5");
    check(countTurns(p) == 1, "T5.1 exactly 1 turn (zigzag would cost 4 + 3*0.5 = 5.5)");
    freePath(p);

    resetAll();
    p = show("T5.2 open 4x4, (0,0) -> (3,3), mode 2 Chebyshev", findPCBPath(G, 4, 4, 0, 0, 3, 3, W, 2));
    checkWellFormed(p, "T5.2");
    check(near(finalG(p), 6.5) && countTurns(p) == 1, "T5.2 L-shape: 6 steps + 1 bend = 6.5 (staircase: 6 + 5*0.5 = 8.5)");
    freePath(p);

    resetAll();
    G[0][1] = 1; G[1][1] = 1;
    p = show("T5.3 3x3 with (0,1),(1,1) blocked, (0,0) -> (0,2): forced U-turn", findPCBPath(G, 3, 3, 0, 0, 0, 2, W, 1));
    checkWellFormed(p, "T5.3");
    check(names(p) == "(0,0) > (1,0) > (2,0) > (2,1) > (2,2) > (1,2) > (0,2)", "T5.3 route down, across, up");
    check(near(finalG(p), 7.0) && countTurns(p) == 2, "T5.3 6 steps + 2 bends = 7");
    freePath(p);

    // Graph construction: pre-fill with junk to prove the matrix is cleared.
    resetAll();
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 100; ++j) W[i][j] = 9.0;
    G[1][1] = 1;
    p = show("T5.4 3x3 with obstacle at centre (1,1), (0,0) -> (2,2)", findPCBPath(G, 3, 3, 0, 0, 2, 2, W, 1));
    checkWellFormed(p, "T5.4");
    check(near(finalG(p), 4.5), "T5.4 around the obstacle: 4 steps + 1 bend = 4.5");
    printMatrixSlice(9);
    check(W[0][1] == 1.0 && W[1][0] == 1.0 && W[0][3] == 1.0 && W[3][0] == 1.0, "T5.4 horizontal (0-1) and vertical (0-3) edges = 1");
    bool centreIsolated = true;
    for (int k = 0; k < 9; ++k) centreIsolated = centreIsolated && W[4][k] == 0.0 && W[k][4] == 0.0;
    check(centreIsolated, "T5.4 blocked cell 4 = (1,1) has no edges");
    check(W[2][3] == 0.0 && W[3][2] == 0.0, "T5.4 no wrap-around edge between (0,2)=2 and (1,0)=3");
    check(W[0][4] == 0.0 && W[0][8] == 0.0, "T5.4 diagonal / far cells are not connected");
    bool symmetric = true;
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) symmetric = symmetric && W[i][j] == W[j][i];
    check(symmetric, "T5.4 matrix is symmetric");
    check(W[50][50] == 0.0 && W[99][0] == 0.0, "T5.4 entries outside the grid are cleared to 0");
    freePath(p);

    resetAll();
    p = show("T5.5 non-square 2x4 grid, (0,0) -> (1,3)", findPCBPath(G, 2, 4, 0, 0, 1, 3, W, 1));
    checkWellFormed(p, "T5.5");
    check(near(finalG(p), 4.5), "T5.5 4 steps + 1 bend = 4.5");
    check(W[0][4] == 1.0 && W[3][4] == 0.0, "T5.5 vertex mapping u = x*n + y with n=4 (0-4 vertical, no 3-4 wrap)");
    freePath(p);

    // Edge cases
    resetAll();
    p = show("T5.6 start == exit (2,0)", findPCBPath(G, 3, 3, 2, 0, 2, 0, W, 1));
    checkSingleNode(p, "T5.6", "(2,0)");
    freePath(p);

    resetAll();
    G[1][2] = 1; G[2][1] = 1;
    p = show("T5.7 exit (2,2) walled in by (1,2),(2,1)", findPCBPath(G, 3, 3, 0, 0, 2, 2, W, 1));
    check(p == nullptr, "T5.7 unreachable: nullptr");
    freePath(p);

    check(findPCBPath(G, 3, 3, 1, 2, 0, 0, W, 1) == nullptr, "T5.8 start on obstacle: nullptr");
    check(findPCBPath(G, 3, 3, 0, 0, -1, 0, W, 1) == nullptr, "T5.9 exit out of bounds: nullptr");
}

int main() {
    testMesh();
    testAUV();
    testRisk();
    testGame();
    testPCB();

    std::cout << "\n==================== SUMMARY ====================" << std::endl;
    std::cout << "Passed: " << passCount << " / " << (passCount + failCount) << std::endl;
    if (failCount > 0) std::cout << "FAILED: " << failCount << std::endl;
    return failCount > 0 ? 1 : 0;
}
