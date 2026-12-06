/**
* *********************************************************
*
* @file: rrt_star_geo.c
* @brief: 增加几何角度约束，让路径点拐点较小
* @author: xzr
* @date: 2025-03-05
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#include "rrt_internal.h"

int chk_angle_range(Node *parent, Node *child, double angle)
{
    if (!parent || !child || !(angle >= 0)) return 0;
    if (!parent->parent || angle >= M_PI) return 1;
    double incoming = atan2(parent->y-parent->parent->y,parent->x-parent->parent->x);
    double outgoing = atan2(child->y-parent->y,child->x-parent->x);
    return fabs(pi2pi(outgoing-incoming)) <= angle;
}

static double radius(int count)
{
    return count > 1 ? 80*sqrt(log(count)/count) : 0;
}

static int clear_edge(Node *a, Node *b, const ObstacleSet *set, double left, double right, double angle)
{
    double line[2][2] = {{a->x,a->y},{b->x,b->y}};
    return chk_angle_range(a,b,angle) && !obstacle_set_chk_line_exp(set,line,left,right);
}

Node *nearest_angle_set(Node *tree, int n, Node next, double angle,
    const ObstacleSet *set, double left, double right)
{
    if (n < 1) return NULL;
    Node *best = next.parent;
    if (best && !clear_edge(best,&next,set,left,right,angle)) best = NULL;
    double cost = best ? best->cost+hypot(best->x-next.x,best->y-next.y) : DBL_MAX;
    double r = radius(n);
    for (int i = 0; i < n; ++i) {
        double d = hypot(next.x-tree[i].x,next.y-tree[i].y);
        if (d < r && tree[i].cost+d < cost && clear_edge(&tree[i],&next,set,left,right,angle)) {
            best = &tree[i];
            cost = tree[i].cost+d;
        }
    }
    return best;
}

Node *nearest_in_neighborhood_angle(Node *tree, int n, Node next, double angle,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right)
{
    ObstacleSet set = {poly,edges,count,NULL};
    return nearest_angle_set(tree,n,next,angle,&set,left,right);
}

static void update_descendants(Node *tree, int n, Node *parent)
{
    Node *queue[MAX_NODES];
    int head = 0, tail = 0;
    queue[tail++] = parent;
    while (head < tail) {
        Node *p = queue[head++];
        for (int i = 1; i < n; ++i) {
            if (tree[i].parent == p) {
                tree[i].cost = p->cost+hypot(tree[i].x-p->x,tree[i].y-p->y);
                queue[tail++] = &tree[i];
            }
        }
    }
}

void rewire_angle_set(Node *tree, int n, Node *added, const ObstacleSet *set, double left, double right, double angle)
{
    if (!added || n < 2 || n > MAX_NODES) return;
    double r = radius(n);
    for (int i = 1; i < n; ++i) {
        Node *node = &tree[i];
        double d = hypot(node->x-added->x,node->y-added->y), cost = added->cost+d;
        if (node == added || d >= r || cost >= node->cost ||
            !clear_edge(added,node,set,left,right,angle)) continue;
        /* Ancestors cannot improve in a tree with nonnegative edge costs. */
        Node proposed = *node;
        proposed.parent = added;
        int valid = 1;
        if (angle < M_PI) {
            for (int j = 1; j < n && valid; ++j)
                if (tree[j].parent == node) valid = chk_angle_range(&proposed,&tree[j],angle);
        }
        if (valid) {
            node->parent = added;
            node->cost = cost;
            update_descendants(tree,n,node);
        }
    }
}

void rewire_angle(Node *tree, int n, Node *added, double poly[][MAX_VERTICES][2], int count,
                  int edges[], double left, double right, double angle)
{
    ObstacleSet set = {poly,edges,count,NULL};
    rewire_angle_set(tree,n,added,&set,left,right,angle);
}

int rrt_star_geo(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, const char *filename, double step, int xa, int xb, int ya, int yb, double angle)
{
    return rrt_search(start,goal,poly,count,edges,left,right,filename,step,xa,xb,ya,yb,angle,1);
}
