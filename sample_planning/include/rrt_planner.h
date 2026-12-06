/**
* *********************************************************
*
* @file: rrt_planner.h
* @brief: rrt路径搜索算法
* @author: xzr
* @date: 2025-01-14
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/
#ifndef RRT_PLANNER_H_
#define RRT_PLANNER_H_

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <math_help.h>
#include <chk_collision.h>

#define MAX_NODES 500          // 最大节点数

/**
 * @brief 节点结构体
 * @author xzr 2025-01-14 
*/
typedef struct Node 
{
    double x, y;                // 节点的坐标
    struct Node* parent;        // 父节点
    double cost;                // 从起点到当前节点的路径代价
} Node;

/**
 * @brief 判断节点是否出界
 * @author xzr 2025-01-14 
 * @param x x坐标
 * @param y y坐标
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return 1: 在边界内（含边界），0: 出界
*/
int is_within_bounds(double x, double y, double xa, double xb, double ya, double yb);

/**
 * @brief 随机生成一个点，满足边界要求
 * @author xzr 2025-01-14 
 * @param xa x起点
 * @param xb x终点
 * @param ya y起点
 * @param yb y终点
 * @return 随机生成的点
*/
Node random_sample(int xa, int xb, int ya, int yb);

/**
 * @brief 找到距离随机点最近的节点
 * @author xzr 2025-01-14 
 * @param tree 已有的生成树 
 * @param node_count 树中的节点数 
 * @param target 随机采样的目标点 
 * @return 指向最近节点的指针
*/
Node* nearest_node(Node* tree, int node_count, Node target);

/**
 * @brief 沿随机采样点方向延伸一个节点
 * @author xzr 2025-01-14 
 * @param nearest 最近节点的指针
 * @param target 随机采样的目标点
 * @param step 节点延伸步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return 返回延伸的节点
*/
Node steer(Node* nearest, Node target, double step, double xa, double xb, double ya, double yb);

/**
 * @brief 由tree得到路径，将有关节点输出为output.txt文件，注意是反向回溯路径
 * @author xzr 2025-01-14 
 * @param goal_node 目标节点
 * @param filename 要写入的文件名
*/
int get_path(Node* goal_node, const char *filename);

/**
 * @brief rrt算法，将生成的路径输出到output.txt
 * @author xzr 2025-01-14 
 * @param start 起始节点
 * @param goal 目标节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
 * @param filename 写入数据文件名
 * @param step 节点间步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return TRUE(1)找到路径 or FALSE(0)没找到路径
*/
int rrt(Node start, Node goal, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], 
    double exp, const char *filename, double step, int xa, int xb, int ya, int yb);

/**
 * @brief 在邻域内找到代价最小的节点
 * @author xzr 2025-02-06 
 * @param tree 已有的生成树
 * @param node_count 树中的节点数
 * @param new_node 新生成的节点
 * @return 邻域内代价最小节点的指针
*/
Node* nearest_in_neighborhood(Node* tree, int node_count, Node new_node, double poly[][MAX_VERTICES][2], int count, int edges[], double exp);

/**
 * @brief 重新布线，更新邻域内节点的父节点和路径代价
 * @author xzr 2025-02-06 
 * @param tree 已有生成树
 * @param node_count 树中的节点数
 * @param new_node 新生成的节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
*/
void rewire(Node* tree, int node_count, Node* new_node, 
            double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp);

/**
 * @brief rrt*算法，将生成的路径输出到output.txt
 * @author xzr 2025-02-06 
 * @param start 起始节点
 * @param goal 目标节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
 * @param filename 写入数据的文件名称
 * @param step 节点间的步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return TRUE(1)找到路径 or FALSE(0)没找到路径
*/
int rrt_star(Node start, Node goal, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[],
    double exp, const char *filename, double step, int xa, int xb, int ya, int yb);

/**
 * @brief 判断新生成的节点是否在相邻节点的指定角度范围内
 * @author xzr 2025-03-05 
 * @param near_node 新节点附近的节点
 * @param new_node 新节点
 * @param angle 指定的角度范围
 * @return TRUE(1) or FALSE(0)
*/
int chk_angle_range(Node* near_node, Node* new_node, double angle);

/**
 * @brief 在邻域内找到代价最小的节点，同时要满足角度约束
 * @author xzr 2025-03-05  
 * @param tree 已有的生成树
 * @param node_count 树中的节点数
 * @param new_node 新生成的节点
 * @param angle 指定的角度范围
 * @return 邻域内代价最小节点且满足角度约束的指针
*/
Node* nearest_in_neighborhood_angle(Node* tree, int node_count, Node new_node, double angle,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right);

/**
 * @brief 重新布线，更新邻域内节点的父节点和路径代价，同时满足角度约束
 * @author xzr 2025-03-05
 * @param tree 已有生成树
 * @param node_count 树中的节点数
 * @param new_node 新生成的节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_left 左扩展系数
 * @param exp_right 右扩展系数
 * @param angle 指定的角度范围
*/
void rewire_angle(Node* tree, int node_count, Node* new_node, 
    double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], 
    double exp_left, double exp_right, double angle);

/**
 * @brief rrt*加上角度几何约束算法，将生成的路径输出到output.txt
 * @author xzr 2025-03-05
 * @param start 起始节点
 * @param goal 目标节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_left 左扩展系数
 * @param exp_right 右扩展系数
 * @param filename 写入数据的文件名称
 * @param step 节点间的步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @param angle 指定角度范围
 * @return TRUE(1)找到路径 or FALSE(0)没找到路径
 */
int rrt_star_geo(Node start, Node goal, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[],
    double exp_left, double exp_right, const char *filename, double step, int xa, int xb, int ya, int yb, double angle);

/* Prune redundant intermediate waypoints via optimal line-of-sight DP and
   straighten remaining corners while preserving bounds, obstacle clearance
   (left, right), and turn-angle limit. points[] is ordered start -> goal.
   Returns the pruned waypoint count (0 on invalid input). */
int rrt_prune_path(Point points[], int n, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, double xa, double xb, double ya, double yb, double angle);

/* On success the goal is the final node. Every parent points into the caller's
   buffer. Capacity is 1..MAX_NODES. Zero means no complete path was found. */
int rrt_build_tree(Node tree[], int capacity, Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, double step, int xa, int xb, int ya, int yb,
    double angle, int optimize);

int rrt_search_points(Node start, Node goal, const ObstacleSet *set,
    double left, double right, Point forward[MAX_NODES], double step,
    int xa, int xb, int ya, int yb, double angle, int optimize);

int rrt_search(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, const char *filename, double step, int xa, int xb, int ya, int yb,
    double angle, int optimize);

#endif
