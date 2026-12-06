#ifndef RRT_INTERNAL_H
#define RRT_INTERNAL_H
#include <rrt_planner.h>

Node *nearest_angle_set(Node *tree, int n, Node next, double angle,
    const ObstacleSet *set, double left, double right);
void rewire_angle_set(Node *tree, int n, Node *added, const ObstacleSet *set, double left, double right, double angle);
#endif
