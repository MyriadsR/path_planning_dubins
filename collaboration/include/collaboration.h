/**
* *********************************************************
*
* @file: collaboration.h
* @brief: 协同路径规划
* @author: xzr
* @date: 2025-02-23
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#ifndef COLLABORATION_H
#define COLLABORATION_H

#include <route.h>
#include <chk_collision.h>

/**
 * @brief 评估不同增长策略对应的增长余量
 * @author xzr 2025-03-08 
 * @param elon_type 增长的类型
 * @param start 起始点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 仿真步长
 * @param poly 多个多边形集合
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_l 左扩展系数
 * @param exp_r 右扩展系数
 * @param l_max 最大增长量，不算半径
 * @param elon_step 增长的步长，不算半径
 * @return 能增长的余量
*/
double tolerance_elongation(int elon_type, double start[3], double goal[3], double max_curv, double step, 
    double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_l, double exp_r,
    double l_max, double elon_step);


/* Limits, increments, capacities and allocations are all in world length units. */
double tolerance_elongation_dir(int type, double start[3], double goal[3], double k, double step,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right,
    double limit, double increment, int dir);
double plan_tolerance(const DubinsPlan *plan, int dir, double poly[][MAX_VERTICES][2], int count,
    int edges[], double left, double right, double limit, double increment);
int water_fill(const double capacity[], int n, double request, double allocation[]);
int synchronize_route(const Route *route, double target, double poly[][MAX_VERTICES][2], int count,
    int edges[], double left, double right, double step, const char *filename);
/* Unit-speed XY polylines. The last arrival interval includes both stationary endpoints. */
int check_trajectory_pair(const double a[][3], int na, const double b[][3], int nb,
    double radius, double *minimum);
int check_route_pair(const char *first, const char *second, double radius, double *minimum);
#endif