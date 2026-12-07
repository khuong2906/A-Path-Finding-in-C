#ifndef PATHNODE_H
#define PATHNODE_H

#include <string>

struct PathNode {
    std::string name;
    double f;
    double g;
    double h;
    double pSafe;
    PathNode* next;
};

// Allocates a node with f = g + h and next = nullptr.
PathNode* createNode(const std::string& name, double g, double h);

// Frees every node in the list starting at head.
void freePath(PathNode* head);

#endif
