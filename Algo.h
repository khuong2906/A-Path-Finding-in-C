#ifndef ALGO_H
#define ALGO_H

#include "PathNode.h"

const double INF = 1e18;

// Task 1
PathNode* findMeshPath(double weightMatrix[100][100], int startNode, int goalNode);

// Task 2
PathNode* findAUVPath(double weightMatrix[100][100], int coords[100][3], int startPoint, int goalPoint, int mode);

// Task 3
PathNode* findProbabilisticPath(double distMatrix[100][100], double riskMatrix[100][100], int coords[100][2], int startPoint, int goalPoint, double lambda, int mode);

// Task 4
PathNode* findGamePath(int mapGrid[100][100], int m, int n, int startX, int startY, int goalX, int goalY, int mode);

// Task 5
PathNode* findPCBPath(int pcbGrid[100][100], int m, int n, int startX, int startY, int exitX, int exitY, double weightMatrix[100][100], int mode);

#endif
