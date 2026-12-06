/**
* *********************************************************
*
* @file: chk_collision.h
* @brief: 碰撞检测
* @author: xzr
* @date: 2025-01-12
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#ifndef CHK_COLLISION_H_
#define CHK_COLLISION_H_

#define MAX_VERTICES 10 
#define MAX_POINTS 5000
#define ELON_L 0            // 向左增长标识符
#define ELON_R 1            // 向右增长标识符

#include <math_help.h>
#include <math.h>
#include <float.h>
#include <string.h>
#include <stdlib.h>
enum
{
    DUBINS_NONE = -1,
    DUBINS_L = 0,
    DUBINS_S = 1,
    DUBINS_R = 2
};

void NewPoseGet(int mode, double length, double max_curv, const double init_pose[], double new_pose[]);

/**
 * @brief 线段与多边形线段碰撞检测
 * @author xzr 2025-01-12 
 * @param line 待检测的线段
 * @param crnt_poly 多边形的各个顶点
 * @param seg_count 多边形的边数
 * @return TRUE(1) or FALSE(0)
*/
int chk_line_collision(double line[2][2], double crnt_poly[][2], int seg_count);

/**
 * @brief 检测多个多边形与扩展后直线的碰撞
 * @author xzr 2025-01-13 
 * @param line 待检测的直线
 * @param poly 多个多边形集合
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
 * @return TRUE(1) or FALSE(0)
*/
int chk_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp);

/**
 * @brief 检测多个多边形与左右不同扩展直线的碰撞
 * @author xzr 2025-03-06 
 * @param line 待检测的直线
 * @param poly 多个多边形集合，是三维矩阵，1:个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_left 左扩展系数
 * @param exp_right 右扩展系数
 * @return TRUE(1) or FALSE(0)
*/
int chk_LR_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_left, double exp_right);

/**
 * @brief 定义一个圆弧结构体
 * @author xzr 2025-01-26 
 * @param x 圆心x坐标
 * @param y 圆心y坐标
 * @param radius 圆弧半径
 * @param init_angle 初始圆弧角度(逆时针)，极坐标theta，范围在[0, 2pi)
 * @param end_angle 结束圆弧角度(逆时针)，极坐标theta，范围在[0, 2pi)
*/
typedef struct
{
    double x;
    double y;
    double radius;
    double init_angle;
    double end_angle;
    double sweep_angle; /* CCW radians. Zero-initialize Arc to infer sweep from endpoints. */
} Arc;

/* The set borrows the vertex and edge-count arrays. Keep them alive and
   immutable until free. Initialize a fresh set, or free it before reusing it. */
typedef struct {
    double (*poly)[MAX_VERTICES][2];
    const int *edges;
    int count;
    struct ObstacleCache *cache;
} ObstacleSet;

int obstacle_set_init(ObstacleSet *set, double poly[][MAX_VERTICES][2], int count, int edges[]);
void obstacle_set_free(ObstacleSet *set);
int obstacle_set_chk_line_exp(const ObstacleSet *set, double line[2][2], double left, double right);
int obstacle_set_chk_capsule(const ObstacleSet *set, double line[2][2], double radius);
void obstacle_set_side_clearances(const ObstacleSet *set, double line[2][2], double limit,
    double *left_clear, double *right_clear);
int obstacle_set_judge_elong_dir(const ObstacleSet *set, double line[2][2], double limit);
int obstacle_set_chk_arc(const ObstacleSet *set, Arc arc, double exp_out, double exp_in);
int obstacle_set_chk_segments(const ObstacleSet *set, const int mode[], const double length[], int n,
    double curvature, const double start[], double left, double right);

void chk_line_side_clearances(double line[2][2], double poly[][MAX_VERTICES][2], int count,
    int edges[], double limit, double *left_clear, double *right_clear);
int chk_line_capsule_collision(double line[2][2], double poly[][MAX_VERTICES][2], int count,
    int edges[], double radius);


/**
 * @brief 扩展圆弧与多边形线段碰撞检测
 * @author xzr 2025-01-26 
 * @param arc 待检测圆弧
 * @param poly 多个多边形集合
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_out 左扩展系数
 * @param exp_in 右扩展系数
 * @return TRUE(1) or FALSE(0)
*/
int chk_arc_poly_collision(Arc arc, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_out, double exp_in);

/**
 * @brief 检验单个多边形与圆弧的交点是否在圆弧上
 * @author xzr 2025-01-26 
 * @ref https://blog.csdn.net/weixin_51545953/article/details/130419439
 * @param crnt_poly 多边形顶点集合
 * @param seg_count 多边形边数
 * @param arc 待检测圆弧，注意圆弧角度都为逆时针旋转
 * @return TRUE(1) or FALSE(0)
*/
int chk_arc_angle_overlap(double crnt_poly[][2], int seg_count, Arc arc);

/**
 * @brief 检测线段与圆弧交点是否在圆弧上
 * @author xzr 2025-01-27 
 * @param line 线段坐标
 * @param arc 待检测圆弧
 * @param x 交点x坐标
 * @param y 交点y坐标
 * @return TRUE(1) or FALSE(0)
*/
int chk_single_overlap(double line[2][2], Arc arc, double x, double y);

/**
 * @brief dubins路径碰撞检测
 * @author xzr 2025-02-03 
 * @param mode dubins运动方式
 * @param length 运动长度
 * @param max_curv 最大曲率
 * @param init_pose 初始点
 * @param poly 多个多边形集合
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_l 左扩展系数
 * @param exp_r 右扩展系数
 * @return TRUE(1) or FALSE(0)
*/
int chk_segments_collision(const int mode[], const double length[], int n, double curvature,
    const double start[], double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right);
int chk_dubins_collision(const int mode[3], const double length[3], const double max_curv, const double init_pose[3], 
                            double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_l, double exp_r);

/**
 * @brief 找出相同时间内不符合安全半径的交叉点
 * @author xzr 2025-02-26 
 * @param points1 路径点1
 * @param points2 路径点2
 * @param num 总路径点数
 * @param r 安全半径
*/
/* Inputs share a time grid. Returns the number of overlapping sample pairs,
   or -1 on error. A non-NULL filename appends the matching pairs. */
int chk_safe_cross_to(double points1[][3], double points2[][3], int num, double r, const char *filename);
int chk_safe_cross(double points1[][3], double points2[][3], int num, double r);

/**
 * @brief 在指定位置生成一个指定长宽的矩形障碍物
 * @author xzr 2025-03-01 
 * @param obs 障碍物矩阵
 * @param length 矩形长度
 * @param width 矩形宽度
 * @param centre 矩形中心
*/
void gen_rec_obs(double obs[][2], double length, double width, double centre[2]);

/**
 * @brief 随机生成指定数量和间距的矩形障碍物
 * @author xzr 2025-03-01 
 * @param obs 生成的障碍物顶点数组
 * @param num 生成的障碍物数量
 * @param dist 各障碍物中心的最小距离
 * @param rang_length 障碍物所在区间x轴范围
 * @param rang_width 障碍物所在区间y轴范围
 * @param length 障碍物x轴范围
 * @param width 障碍物y轴范围
 * @param start 起始点坐标
 * @param goal 目标点坐标
*/
/* Returns the number actually placed (possibly less than num), or -1 for invalid ranges. */
int rand_gen_rec_obs_multi(double obs[][MAX_VERTICES][2], int num, double dist,
    const int xr[], const int yr[], const int lengths[], const int widths[],
    const double avoid[][2], int avoid_count);
int rand_gen_rec_obs(double obs[][MAX_VERTICES][2], int num, double dist, int rang_length[], int rang_width[],
    int length[], int width[], double start[2], double goal[2]);

/**
 * @brief 判断直线增长方向
 * @author xzr 2025-06-26
 * @param line 待检测的直线
 * @param poly 多个多边形集合
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_max 最大扩展系数
 * @return ELON_L(0) or ELON_R(1)
 */
int judge_elong_dir(double line[2][2], double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_max);

#endif