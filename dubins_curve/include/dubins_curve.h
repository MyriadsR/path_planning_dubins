/**
* *********************************************************
*
* @file: dubins_curve.h
* @brief: dubins curve generation
* @author: xzr
* @date: 2025-01-04
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/
#ifndef DUBINS_CURVE_H_
#define DUBINS_CURVE_H_

#include <math.h>
#include <stdio.h>
#include <float.h>
#include <math_help.h>
#include <string.h>
#include <chk_collision.h>



enum
{
    INVALID = -1,
    CCC = 0,
    O1 = 1,
    O2 = 2,
    O3 = 3,
    O4 = 4,
    O5 = 5,
    O6 = 6
};

/** 
 * @brief 建立一个dubins结构体
 * @author xzr 2025-01-04 
*/
typedef struct dubins_curve
{
    int DubinsMode[3];       // 每段对应的模式
    double DubinsLength[3];  // 每段对应长度类型
    double max_curv;         // 最大曲率 
    double start[3];            // 出发点
    double goal[3];            // 目标点
    double step;            // 仿真步长
} DubinsCurve;

/* Segment lengths and interpolation step are in units of the turning radius. */
typedef struct {
    int count, mode[8];
    double length[8];
} DubinsSegments;

typedef struct {
    double start[3], goal[3], curvature, alpha, beta, distance, cost;
    int type;
    DubinsSegments shortest;
} DubinsPlan;

int dubins_plan(const double start[3], const double goal[3], double curvature, DubinsPlan *plan);
int dubins_extend(const DubinsPlan *plan, double extra, int dir, DubinsSegments *path);
int dubins_write(const DubinsPlan *plan, const DubinsSegments *path, double step, const char *filename);

/**
 * @brief LSL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LSL_GET(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief RSR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RSR_GET(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief LSR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LSR_GET(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief RSL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RSL_GET(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief RLR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RLR_GET(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief RLR2, 当在o6区域时CCC类型会有两种路径
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RLR_GET2(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief LRL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LRL_GET(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief LRL2, 当在o6区域时CCC类型会有两种路径
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LRL_GET2(const double alpha, const double beta, const double dist, int mode[], double length[]);

/**
 * @brief 选择最短路径
 * @author xzr 2025-02-12 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param Mode DubinsMode
 * @param DubinsLength DubinsLength
 * @param best_length 最佳dubins路径长度
 * @param best_mode 最佳dubins类型
 * @return best_cost 最佳cost
*/
double Best_Curve(const double alpha, const double beta, const double dist, int Mode[], double DubinsLength[], 
                double best_length[], int best_mode[]);

/**
 * @brief dubins新路径点
 * @author xzr 2025-01-04 
 * @param mode dubins运动方式
 * @param length 运动长度
 * @param max_curv 最大曲率
 * @param init_pose 初始点
 * @param new_pose 运动后的点
*/
void NewPoseGet(const int mode, const double length, const double max_curv, const double init_pose[], double new_pose[]);

/**
 * @brief Interpolate a path from x[0], y[0], yaw[0]. Return the number of points,
 * or zero on invalid input/insufficient capacity (outputs are then untouched).
 * @author xzr 2025-02-12 
 * @param path_x 内插点x坐标
 * @param path_y 内插点y坐标
 * @param path_yaw 内插点角度
 * @param mode dubins类型
 * @param mode_l dubins类型总数
 * @param length dubins类型的长度
 * @param step 步长
 * @param max_curv 最大曲率
*/
int InterpPath(double path_x[], double path_y[], double path_yaw[], const int mode[], int mode_l, const double length[], double step, double max_curv, int max_points);

/**
 * @brief 将dubins坐标点转换到世界坐标系,并且将转换后的坐标写入output_elongation.txt
 * @author xzr 2025-02-23 
 * @param path_x dubins坐标系下x坐标
 * @param path_y dubins坐标系下y坐标
 * @param path_yaw dubins坐标系下yaw
 * @param sx 起始点与目标点相对x坐标
 * @param sy 起始点与目标点相对y坐标
 * @param points_num 总坐标点数
 * @param theta dubins坐标系与世界坐标系相对旋转角度
 * @param best_cost Reserved for source compatibility.
 * @param max_curv 最大曲率
 * @param filename 要写入的文件名
*/
int ConvertToWorld(double path_x[], double path_y[], double path_yaw[], double sx, double sy,
    int points_num, double theta, double best_cost, double max_curv, const char *filename);

/**
 * @brief 生成dubins路径
 * @author xzr 2025-01-04 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param filename 要写入的文件名
 * @return best_cost dubins路径代价
*/
double PathGen(double start[3], double goal[3], double max_curv, double step, const char *filename);

/**
 * @brief 检测生成的dubins路径是否发生碰撞
 * @author xzr 2025-02-04 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param poly 多个多边形集合
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp_l 左扩展系数
 * @param exp_r 右扩展系数
 * @return TRUE(1) or FALSE(0)
*/
int PathGen_ChkCollision(double start[3], double goal[3], double max_curv, double step, 
    double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_l, double exp_r);

/**
 * @brief 判断增长的路径类型
 * @author xzr 2025-03-08 
 * @param start 起始点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @return 增长的路径类型
*/
int elong_judge(double start[], double goal[], double max_curv);

/**
 * @brief dubins路径增长
 * @author xzr 2025-02-12 
 * @ref Elongation of curvature-bounded path
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的长度(注意要除以半径r)
 * @param filename 要写入的文件名
*/
int Dubins_Elongation(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief dubins路径增长(根据左右扩展空间大小进行增长)
 * @author xzr 2025-06-27
 * @ref Elongation of curvature-bounded path
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的长度(注意要除以半径r)
 * @param filename 要写入的文件名
 * @param elon_dir 增长方向
*/
int Dubins_Elongation_Dir(double start[3], double goal[3], double max_curv, double step,
                        double l, const char *filename, int elon_dir);

/**
 * @brief ccc类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_ccc(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief o1类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_o1(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief o2类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_o2(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief o3类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_o3(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief o3类型路径增长(根据安全空间不同选择方向)
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
 * @param elon_dir 增长方向
*/
int elong_o3_dir(double start[3], double goal[3], double max_curv, double step,
                double l, const char *filename, int elon_dir);

/**
 * @brief o4类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_o4(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief o5类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_o5(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief o6类型路径增长
 * @author xzr 2025-02-19 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param l 需要增长的路径
 * @param filename 要写入的文件名
*/
int elong_o6(double start[3], double goal[3], double max_curv, double step, double l, const char *filename);

/**
 * @brief 寻找o6中的最小路径
 * @author xzr 2025-02-12
 * @param start 出发点
 * @param goal 目标点
 * @param min_mode l2对应路径类型
 * @param min_length l2对应路径长度
 * @param max_curv 最大曲率
 * @return min_cost l2长度
 */
/* Normalized threshold, or DBL_MAX on failure. */
double min_curv(double start[], double goal[], int min_mode[], double min_length[], double max_curv);

#endif