/**
* *********************************************************
*
* @file: rrt_star_planner.c
* @brief: RRT*算法
* @author: xzr
* @date: 2025-02-06
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#include <rrt_planner.h>

Node *nearest_in_neighborhood(Node *tree, int n, Node next, double poly[][MAX_VERTICES][2],
    int count, int edges[], double exp)
{
    return nearest_in_neighborhood_angle(tree,n,next,M_PI,poly,count,edges,exp,exp);
}

void rewire(Node *tree, int n, Node *added, double poly[][MAX_VERTICES][2], int count,
    int edges[], double exp)
{
    rewire_angle(tree,n,added,poly,count,edges,exp,exp,M_PI);
}

int rrt_star(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double exp, const char *filename, double step, int xa, int xb, int ya, int yb)
{
    return rrt_search(start,goal,poly,count,edges,exp,exp,filename,step,xa,xb,ya,yb,M_PI,1);
}
