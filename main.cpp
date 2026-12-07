// Demo driver: runs every task on sample input and prints the resulting path.
// Not pasted into the LMS CodeRunner (the grader supplies its own printPath and main).
#include <iostream>
#include <string>

#include "PathNode.h"
#include "Algo.h"

using namespace std;

// Same output format as the printPath given in the assignment (Section 2.3).
// showProb also prints the accumulated safety probability (Task 3).
void printPath(PathNode* head, bool showProb = false) {
    cout << "Solution Path:\n";
    while (head != nullptr) {
        cout << "Node: " << head->name
             << " | f: " << head->f
             << " | g: " << head->g
             << " | h: " << head->h;
        if (showProb) cout << " | P_safe: " << head->pSafe;
        cout << "\n";
        head = head->next;
    }
}

// Prints the path (or "No path found") and frees it.
static void showResult(PathNode* path, bool showProb = false) {
    if (path == nullptr) cout << "No path found\n";
    else printPath(path, showProb);
    freePath(path);
    cout << "\n";
}

static void heading(const string& title) {
    cout << "==================================================================\n"
         << title << "\n"
         << "==================================================================\n";
}

// 100x100 arrays are too large for the stack, so they are static.
static double W[100][100];
static double R[100][100];
static int C3[100][3];
static int C2[100][2];
static int G[100][100];

static void clearAll() {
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

// Undirected edge: same value in both directions.
static void edge(double M[100][100], int u, int v, double w) { M[u][v] = M[v][u] = w; }

static void printGrid(int m, int n) {
    for (int x = 0; x < m; ++x) {
        cout << "  ";
        for (int y = 0; y < n; ++y) cout << G[x][y] << " ";
        cout << "\n";
    }
}

// ---------------------------------------------------------------------------

static void demoMesh() {
    heading("Task 1: Mesh Network Packet Routing with Congestion Penalty");
    clearAll();
    // 0-1-3 and 0-2-3 have the same latency, but node 1 is a busy hub.
    edge(W, 0, 1, 1); edge(W, 1, 3, 1);
    edge(W, 0, 2, 1); edge(W, 2, 3, 1);
    edge(W, 1, 4, 10); edge(W, 1, 5, 10); edge(W, 1, 6, 10);
    cout << "Input: undirected latencies 0-1:1, 1-3:1, 0-2:1, 2-3:1, 1-4:10, 1-5:10, 1-6:10\n"
         << "       start = 0, goal = 3 (node 1 has degree 5, node 2 has degree 2)\n";
    showResult(findMeshPath(W, 0, 3));

    cout << "Input: same network, goal = 7 (node 7 has no links)\n";
    showResult(findMeshPath(W, 0, 7));
}

static void demoAUV() {
    heading("Task 2: AUV Submarine Navigation in 3D Space");
    clearAll();
    // Station 1 is deep, so the shorter route through it pays a depth penalty.
    C3[0][0] = 0; C3[0][1] = 0; C3[0][2] = 0;
    C3[1][0] = 4; C3[1][1] = 3; C3[1][2] = 50;
    C3[2][0] = 4; C3[2][1] = 3; C3[2][2] = 0;
    C3[3][0] = 8; C3[3][1] = 6; C3[3][2] = 0;
    edge(W, 0, 1, 6); edge(W, 1, 3, 6);
    edge(W, 0, 2, 7); edge(W, 2, 3, 7);
    edge(W, 0, 3, 20);
    cout << "Input: stations 0(0,0,0) 1(4,3,50) 2(4,3,0) 3(8,6,0)\n"
         << "       energy 0-1:6, 1-3:6, 0-2:7, 2-3:7, 0-3:20, start = 0, goal = 3\n";
    const char* modeName[4] = {"", "Manhattan", "Euclidean", "Chebyshev"};
    for (int mode = 1; mode <= 3; ++mode) {
        cout << "Mode " << mode << " (" << modeName[mode] << "):\n";
        showResult(findAUVPath(W, C3, 0, 3, mode));
    }
}

static void demoRisk() {
    heading("Task 3: Probabilistic Pathfinding under Hazard Risk");
    clearAll();
    // Short but risky route 0-1-3 vs long but safe route 0-2-3.
    C2[0][0] = 0; C2[0][1] = 0;
    C2[1][0] = 1; C2[1][1] = 1;
    C2[2][0] = 1; C2[2][1] = -1;
    C2[3][0] = 2; C2[3][1] = 0;
    edge(W, 0, 1, 2); edge(R, 0, 1, 0.4);
    edge(W, 1, 3, 2); edge(R, 1, 3, 0.4);
    edge(W, 0, 2, 3); edge(R, 0, 2, 0.05);
    edge(W, 2, 3, 3); edge(R, 2, 3, 0.05);
    cout << "Input: points 0(0,0) 1(1,1) 2(1,-1) 3(2,0), start = 0, goal = 3\n"
         << "       0-1: d=2 risk=0.4, 1-3: d=2 risk=0.4 (short/risky)\n"
         << "       0-2: d=3 risk=0.05, 2-3: d=3 risk=0.05 (long/safe)\n";
    cout << "lambda = 1, mode 2 (Euclidean):\n";
    showResult(findProbabilisticPath(W, R, C2, 0, 3, 1.0, 2), true);
    cout << "lambda = 10, mode 1 (Manhattan):\n";
    showResult(findProbabilisticPath(W, R, C2, 0, 3, 10.0, 1), true);
}

static void demoGame() {
    heading("Task 4: Game Character Navigation with Multi-Terrain Obstacles");
    clearAll();
    // 0 = flat, 2 = swamp, 1 = obstacle
    int map[5][5] = {
        {0, 0, 0, 0, 0},
        {0, 1, 1, 2, 0},
        {0, 0, 2, 1, 0},
        {1, 0, 0, 0, 0},
        {0, 0, 1, 0, 0},
    };
    for (int x = 0; x < 5; ++x)
        for (int y = 0; y < 5; ++y) G[x][y] = map[x][y];
    cout << "Input: 5x5 grid (0 flat, 2 swamp, 1 obstacle), start (0,0), goal (4,4)\n";
    printGrid(5, 5);
    cout << "Mode 1 (Manhattan):\n";
    showResult(findGamePath(G, 5, 5, 0, 0, 4, 4, 1));
    cout << "Mode 2 (Chebyshev):\n";
    showResult(findGamePath(G, 5, 5, 0, 0, 4, 4, 2));

    clearAll();
    G[0][1] = 1;
    cout << "Input: 2x2 grid, obstacle at (0,1), start (0,0), goal (1,1)\n"
         << "       (Down-Right would cut the corner of (0,1), so it is not allowed)\n";
    printGrid(2, 2);
    showResult(findGamePath(G, 2, 2, 0, 0, 1, 1, 2));
}

static void demoPCB() {
    heading("Task 5: VLSI PCB Wire Routing with Bending Penalty");
    clearAll();
    // 0 = free, 1 = blocked
    int board[4][4] = {
        {0, 0, 0, 0},
        {0, 1, 1, 0},
        {0, 0, 1, 0},
        {1, 0, 0, 0},
    };
    for (int x = 0; x < 4; ++x)
        for (int y = 0; y < 4; ++y) G[x][y] = board[x][y];
    cout << "Input: 4x4 PCB (1 = blocked), pin (0,0), exit pad (3,3), mode 1 (Manhattan)\n";
    printGrid(4, 4);
    showResult(findPCBPath(G, 4, 4, 0, 0, 3, 3, W, 1));

    cout << "Populated weight matrix (vertex = x * 4 + y, 0 = no edge):\n     ";
    for (int j = 0; j < 16; ++j) cout << (j < 10 ? "   " : "  ") << j;
    cout << "\n";
    for (int i = 0; i < 16; ++i) {
        cout << (i < 10 ? "   " : "  ") << i << ":";
        for (int j = 0; j < 16; ++j) {
            if (W[i][j] == 0.0) cout << "   .";
            else if (W[i][j] == 1.0) cout << "   1";
            else cout << " " << W[i][j];
        }
        cout << "\n";
    }
    cout << "\n";
}

int main() {
    demoMesh();
    demoAUV();
    demoRisk();
    demoGame();
    demoPCB();
    return 0;
}
