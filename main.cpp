// Local test driver only -- NOT submitted. The LMS CodeRunner supplies its own printPath.
#include <iostream>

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

static void runAndPrint(const char* label, PathNode* path) {
    std::cout << label << ": ";
    printPath(path);
    freePath(path);
}

// static: 100x100 arrays are too large for the stack.
static double weight[100][100];
static double risk[100][100];
static int coords3[100][3];
static int coords2[100][2];
static int grid[100][100];

int main() {
    // Tiny sample graph: 0 -1- 1 -2- 2, plus direct edge 0 -5- 2 (0 = no edge).
    weight[0][1] = weight[1][0] = 1;
    weight[1][2] = weight[2][1] = 2;
    weight[0][2] = weight[2][0] = 5;

    runAndPrint("Task 1", findMeshPath(weight, 0, 2));
    runAndPrint("Task 2", findAUVPath(weight, coords3, 0, 2, 0));
    runAndPrint("Task 3", findProbabilisticPath(weight, risk, coords2, 0, 2, 0.5, 0));
    runAndPrint("Task 4", findGamePath(grid, 3, 3, 0, 0, 2, 2, 0));
    runAndPrint("Task 5", findPCBPath(grid, 3, 3, 0, 0, 2, 2, weight, 0));
    return 0;
}
