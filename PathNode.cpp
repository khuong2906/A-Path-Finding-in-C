#include "PathNode.h"

PathNode* createNode(const std::string& name, double g, double h) {
    PathNode* node = new PathNode;
    node->name = name;
    node->g = g;
    node->h = h;
    node->f = g + h;
    node->pSafe = 0.0;
    node->next = nullptr;
    return node;
}

void freePath(PathNode* head) {
    while (head != nullptr) {
        PathNode* next = head->next;
        delete head;
        head = next;
    }
}
