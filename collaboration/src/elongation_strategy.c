/**
* *********************************************************
*
* @file: elongation_strategy.c
* @brief: 根据障碍物距离采用不同的路径增长策略
* @author: xzr
* @date: 2025-03-08
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#include "route_internal.h"

double plan_tolerance_set(const DubinsPlan *plan, int dir, const ObstacleSet *set, double left, double right, double limit, double increment)
{
    if (!plan || !isfinite(limit) || !isfinite(increment) || limit <= 0 || increment <= 0) return 0;
    const DubinsSegments *base = &plan->shortest;
    if ((dir != ELON_L && dir != ELON_R) ||
        obstacle_set_chk_segments(set,base->mode,base->length,base->count,plan->curvature,
                               plan->start,left,right)) return 0;

    /* For a semicircle insertion only straight/turn/straight moves.
       The prefix and suffix lie on the already checked shortest curve. */
    int semicircle = plan->type == CCC || plan->type == O1 || plan->type == O2;
    int turn_index = plan->type == CCC ? 1 : plan->type == O2 ? 2 : 0;
    double insertion[3];
    memcpy(insertion,plan->start,sizeof(insertion));
    if (semicircle) {
        for (int i = 0; i < turn_index; ++i)
            NewPoseGet(base->mode[i],base->length[i],plan->curvature,insertion,insertion);
        NewPoseGet(base->mode[turn_index],(base->length[turn_index]-M_PI)/2,
                   plan->curvature,insertion,insertion);
    }

    double previous = 0;
    while (previous < limit) {
        double length = fmin(limit,previous+increment);
        if (length <= previous) break;
        DubinsSegments path;
        if (!dubins_extend(plan,length*plan->curvature,dir,&path)) break;
        int moved = semicircle && path.count != base->count;
        int first = moved ? turn_index+1 : 0;
        if (obstacle_set_chk_segments(set,path.mode+first,path.length+first,moved ? 3 : path.count,
            plan->curvature,moved ? insertion : plan->start,left,right)) break;
        previous = length;
    }
    return previous;
}

double plan_tolerance(const DubinsPlan *plan, int dir, double poly[][MAX_VERTICES][2],
    int count, int edges[], double left, double right, double limit, double increment)
{
    ObstacleSet set;
    if (!obstacle_set_init(&set,poly,count,edges)) return 0;
    double result = plan_tolerance_set(plan,dir,&set,left,right,limit,increment);
    obstacle_set_free(&set);
    return result;
}

double tolerance_elongation_dir(int type, double start[3], double goal[3], double k, double step,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right,
    double limit, double increment, int dir)
{
    DubinsPlan p;
    if (!(step > 0) || !dubins_plan(start,goal,k,&p) || type != p.type) return 0;
    return plan_tolerance(&p,dir,poly,count,edges,left,right,limit,increment);
}

double tolerance_elongation(int type, double start[3], double goal[3], double k, double step,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right,
    double limit, double increment)
{
    return tolerance_elongation_dir(type,start,goal,k,step,poly,count,edges,left,right,limit,increment,ELON_L);
}

int water_fill(const double capacity[], int n, double request, double allocation[])
{
    if (n < 0 || !(request >= 0) || !isfinite(request) || (n && (!capacity || !allocation))) return 0;
    int active = n;
    for (int i = 0; i < n; ++i) {
        if (!(capacity[i] >= 0) || !isfinite(capacity[i])) return 0;
        allocation[i] = 0;
    }
    double remaining = request;
    while (active && remaining > 0) {
        double share = remaining/active;
        int saturated = 0;
        for (int i = 0; i < n; ++i) {
            if (allocation[i] < 0) continue;
            if (capacity[i] <= share) {
                remaining -= capacity[i];
                allocation[i] = -1;
                ++saturated;
            }
        }
        if (!saturated) {
            for (int i = 0; i < n; ++i)
                if (allocation[i] >= 0) allocation[i] = share;
            remaining = 0;
        }
        active -= saturated;
    }
    for (int i = 0; i < n; ++i)
        if (allocation[i] < 0) allocation[i] = capacity[i];
    return remaining <= 1e-10*fmax(1,request);
}
