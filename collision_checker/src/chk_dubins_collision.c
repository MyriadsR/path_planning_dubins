/**
* *********************************************************
*
* @file: chk_dubins_collision.c
* @brief: dubins曲线碰撞检测
* @author: xzr
* @date: 2025-02-03
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#include <chk_collision.h>

void NewPoseGet(int mode, double length, double curvature, const double pose[], double end[])
{
    double x = pose[0], y = pose[1], yaw = pose[2];
    double angle = mode == DUBINS_L ? length : mode == DUBINS_R ? -length : 0;
    /* Midpoint chord form avoids cancellation at tiny turning angles. */
    double chord = mode == DUBINS_S ? length : 2 * sin(length / 2);
    end[0] = x + chord / curvature * cos(yaw + angle / 2);
    end[1] = y + chord / curvature * sin(yaw + angle / 2);
    end[2] = yaw + angle;
}

int obstacle_set_chk_segments(const ObstacleSet *set, const int mode[], const double length[], int n,
    double curvature, const double start[], double left, double right)
{
    if (!(curvature > 0) || !isfinite(curvature) || !start || !mode || !length || n < 1) return 1;
    double pose[3];
    memcpy(pose,start,sizeof(pose));
    double radius = 1 / curvature;
    for (int i = 0; i < n; ++i) {
        double end[3];
        if (mode[i] < DUBINS_L || mode[i] > DUBINS_R || !(length[i] >= 0) || !isfinite(length[i])) return 1;
        NewPoseGet(mode[i],length[i],curvature,pose,end);
        if (mode[i] == DUBINS_S) {
            double line[2][2] = {{pose[0],pose[1]},{end[0],end[1]}};
            if (obstacle_set_chk_line_exp(set,line,left,right)) return 1;
        } else {
            int sign = mode[i] == DUBINS_L ? 1 : -1;
            double a = pose[2] - sign * M_PI/2;
            Arc arc = {pose[0] - sign*radius*sin(pose[2]), pose[1] + sign*radius*cos(pose[2]),
                       radius, sign > 0 ? a : a-length[i], sign > 0 ? a+length[i] : a, length[i]};
            if (obstacle_set_chk_arc(set,arc,sign > 0 ? right : left,
                                       sign > 0 ? left : right)) return 1;
        }
        memcpy(pose,end,sizeof(pose));
    }
    return 0;
}

int chk_segments_collision(const int mode[], const double length[], int n,
    double curvature, const double start[], double poly[][MAX_VERTICES][2], int count,
    int edges[], double left, double right)
{
    ObstacleSet view = {poly,edges,count,NULL};
    return obstacle_set_chk_segments(&view,mode,length,n,curvature,start,left,right);
}

int chk_dubins_collision(const int mode[3], const double length[3], double curvature,
    const double start[3], double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right)
{
    return chk_segments_collision(mode,length,3,curvature,start,poly,count,edges,left,right);
}
