/**
* *********************************************************
*
* @file: dubins_curve.c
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

#include <dubins_curve.h>

#define UNPACK_DUBINS_INPUTS(alpha, beta)                                                                              \
  double sin_a = sin(alpha);                                                                                           \
  double sin_b = sin(beta);                                                                                            \
  double cos_a = cos(alpha);                                                                                           \
  double cos_b = cos(beta);                                                                                            \
  double cos_a_b = cos(alpha - beta);

/**
 * @brief LSL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LSL_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_lsl = 2 + pow(dist, 2) - 2 * cos_a_b + 2 * dist * (sin_a - sin_b);

    if (p_lsl < 0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_L;
    }
    else
    {
        p_lsl = sqrt(p_lsl);
        double t_lsl = mod2pi(-alpha + atan2(cos_b - cos_a, dist + sin_a - sin_b));
        double q_lsl = mod2pi(beta - atan2(cos_b - cos_a, dist + sin_a - sin_b));
        length[0] = t_lsl;
        length[1] = p_lsl;
        length[2] = q_lsl;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_L;
    }
}

/**
 * @brief RSR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RSR_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rsr = 2 + pow(dist, 2) - 2 * cos_a_b + 2 * dist * (sin_b - sin_a);

    if (p_rsr < 0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_R;
    }
    else
    {
        p_rsr = sqrt(p_rsr);
        double t_rsr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b));
        // double q_rsr = mod2pi(-beta - atan2(cos_a - cos_b, dist - sin_a + sin_b));
        double q_rsr = mod2pi(-beta + atan2(cos_a - cos_b, dist - sin_a + sin_b));
        length[0] = t_rsr;
        length[1] = p_rsr;
        length[2] = q_rsr;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief LSR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LSR_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_lsr = -2 + pow(dist, 2) + 2 * cos_a_b + 2 * dist * (sin_a + sin_b);

    if (p_lsr < 0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_R;
    }
    else
    {
        p_lsr = sqrt(p_lsr);
        double t_lsr = mod2pi(-alpha + atan2(-cos_a - cos_b, dist + sin_a + sin_b) - atan2(-2.0, p_lsr));
        double q_lsr = mod2pi(-beta + atan2(-cos_a - cos_b, dist + sin_a + sin_b) - atan2(-2.0, p_lsr));
        length[0] = t_lsr;
        length[1] = p_lsr;
        length[2] = q_lsr;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief RSL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RSL_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rsl = -2 + pow(dist, 2) + 2 * cos_a_b - 2 * dist * (sin_a + sin_b);

    if (p_rsl < 0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_L;
    }
    else
    {
        p_rsl = sqrt(p_rsl);
        double t_rsl = mod2pi(alpha - atan2(cos_a + cos_b, dist - sin_a - sin_b) + atan2(2.0, p_rsl));
        double q_rsl = mod2pi(beta - atan2(cos_a + cos_b, dist - sin_a - sin_b) + atan2(2.0, p_rsl));
        length[0] = t_rsl;
        length[1] = p_rsl;
        length[2] = q_rsl;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_L;
    }
}

/**
 * @brief RLR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RLR_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rlr = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;

    if (fabs(p_rlr) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
    else
    {
        p_rlr = mod2pi(2 * M_PI - acos(p_rlr));
        // p_rlr = mod2pi(acos(p_rlr));
        // double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + p_rlr / 2.0);
        // double q_rlr = mod2pi(alpha - beta - t_rlr + p_rlr);
        double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + mod2pi(p_rlr / 2.0));
        double q_rlr = mod2pi(alpha - beta - t_rlr + mod2pi(p_rlr));
        length[0] = t_rlr;
        length[1] = p_rlr;
        length[2] = q_rlr;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief RLR2, 当在o6区域时CCC类型会有两种路径
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RLR_GET2(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rlr = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;

    if (fabs(p_rlr) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
    else
    {
        // p_rlr = mod2pi(2 * M_PI - acos(p_rlr));
        p_rlr = mod2pi(acos(p_rlr));
        // double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + p_rlr / 2.0);
        // double q_rlr = mod2pi(alpha - beta - t_rlr + p_rlr);
        double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + mod2pi(p_rlr / 2.0));
        double q_rlr = mod2pi(alpha - beta - t_rlr + mod2pi(p_rlr));
        length[0] = t_rlr;
        length[1] = p_rlr;
        length[2] = q_rlr;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief LRL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LRL_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    // double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;
    double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (-sin_a + sin_b)) / 8.0;

    if (fabs(p_lrl) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
    else
    {
        p_lrl = mod2pi(2 * M_PI - acos(p_lrl));
        // p_lrl = mod2pi(acos(p_lrl));
        double t_lrl = mod2pi(-alpha + atan2(-cos_a + cos_b, dist + sin_a - sin_b) + p_lrl / 2.0);
        // double q_lrl = mod2pi(beta - alpha - t_lrl + p_lrl);
        double q_lrl = mod2pi(mod2pi(beta) - alpha - t_lrl + mod2pi(p_lrl));
        length[0] = t_lrl;
        length[1] = p_lrl;
        length[2] = q_lrl;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
}

/**
 * @brief LRL2, 当在o6区域时CCC类型会有两种路径
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LRL_GET2(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    // double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;
    double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (-sin_a + sin_b)) / 8.0;

    if (fabs(p_lrl) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
    else
    {
        // p_lrl = mod2pi(2 * M_PI - acos(p_lrl));
        p_lrl = mod2pi(acos(p_lrl));
        double t_lrl = mod2pi(-alpha + atan2(-cos_a + cos_b, dist + sin_a - sin_b) + p_lrl / 2.0);
        // double q_lrl = mod2pi(beta - alpha - t_lrl + p_lrl);
        double q_lrl = mod2pi(mod2pi(beta) - alpha - t_lrl + mod2pi(p_lrl));
        length[0] = t_lrl;
        length[1] = p_lrl;
        length[2] = q_lrl;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
}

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
                double best_length[], int best_mode[])
{
    double cost, best_cost = DBL_MAX;           // double最大值
    LSL_GET(alpha, beta, dist, Mode, DubinsLength);
    if (DubinsLength[0] != DUBINS_NONE)
    {
        cost = fabs(DubinsLength[0]) + fabs(DubinsLength[1]) + fabs(DubinsLength[2]);
        if (cost < best_cost)
        {
            best_length[0] = DubinsLength[0];
            best_length[1] = DubinsLength[1];
            best_length[2] = DubinsLength[2];
            best_mode[0] = Mode[0];
            best_mode[1] = Mode[1];
            best_mode[2] = Mode[2];
            best_cost = cost;
        }
        printf("LSL Cost: %f\n", cost);
    }

    RSR_GET(alpha, beta, dist, Mode, DubinsLength);
    if (DubinsLength[0] != DUBINS_NONE)
    {
        cost = fabs(DubinsLength[0]) + fabs(DubinsLength[1]) + fabs(DubinsLength[2]);
        if (cost < best_cost)
        {
            best_length[0] = DubinsLength[0];
            best_length[1] = DubinsLength[1];
            best_length[2] = DubinsLength[2];
            best_mode[0] = Mode[0];
            best_mode[1] = Mode[1];
            best_mode[2] = Mode[2];
            best_cost = cost;
        }
        printf("RSR Cost: %f\n", cost);
    }

    LSR_GET(alpha, beta, dist, Mode, DubinsLength);
    if (DubinsLength[0] != DUBINS_NONE)
    {
        cost = fabs(DubinsLength[0]) + fabs(DubinsLength[1]) + fabs(DubinsLength[2]);
        if (cost < best_cost)
        {
            best_length[0] = DubinsLength[0];
            best_length[1] = DubinsLength[1];
            best_length[2] = DubinsLength[2];
            best_mode[0] = Mode[0];
            best_mode[1] = Mode[1];
            best_mode[2] = Mode[2];
            best_cost = cost;
        }
        printf("LSR Cost: %f\n", cost);
    }

    RSL_GET(alpha, beta, dist, Mode, DubinsLength);
    if (DubinsLength[0] != DUBINS_NONE)
    {
        cost = fabs(DubinsLength[0]) + fabs(DubinsLength[1]) + fabs(DubinsLength[2]);
        if (cost < best_cost)
        {
            best_length[0] = DubinsLength[0];
            best_length[1] = DubinsLength[1];
            best_length[2] = DubinsLength[2];
            best_mode[0] = Mode[0];
            best_mode[1] = Mode[1];
            best_mode[2] = Mode[2];
            best_cost = cost;
        }
        printf("RSL Cost: %f\n", cost);
    }

    RLR_GET(alpha, beta, dist, Mode, DubinsLength);
    if (DubinsLength[0] != DUBINS_NONE)
    {
        cost = fabs(DubinsLength[0]) + fabs(DubinsLength[1]) + fabs(DubinsLength[2]);
        if (cost < best_cost)
        {
            best_length[0] = DubinsLength[0];
            best_length[1] = DubinsLength[1];
            best_length[2] = DubinsLength[2];
            best_mode[0] = Mode[0];
            best_mode[1] = Mode[1];
            best_mode[2] = Mode[2];
            best_cost = cost;
        }
        printf("RLR Cost: %f\n", cost);
    }

    LRL_GET(alpha, beta, dist, Mode, DubinsLength);
    if (DubinsLength[0] != DUBINS_NONE)
    {
        cost = fabs(DubinsLength[0]) + fabs(DubinsLength[1]) + fabs(DubinsLength[2]);
        if (cost < best_cost)
        {
            best_length[0] = DubinsLength[0];
            best_length[1] = DubinsLength[1];
            best_length[2] = DubinsLength[2];
            best_mode[0] = Mode[0];
            best_mode[1] = Mode[1];
            best_mode[2] = Mode[2];
            best_cost = cost;
        }
        printf("LRL Cost: %f\n", cost);
    }

    if (best_cost == DBL_MAX)
    {
        printf("路径生成失败");
        return best_cost;
    }
    printf("Best Mode: %d, %d, %d\n", best_mode[0], best_mode[1], best_mode[2]);
    printf("Best Cost: %f\n", best_cost);

    return best_cost;
}

/**
 * @brief dubins新路径点
 * @author xzr 2025-01-04 
 * @param mode dubins运动方式
 * @param length 运动长度
 * @param max_curv 最大曲率
 * @param init_pose 初始点
 * @param new_pose 运动后的点
*/
void NewPoseGet(const int mode, const double length, const double max_curv, const double init_pose[], double new_pose[])
{
    double x = init_pose[0], y = init_pose[1], yaw = init_pose[2];

    if (mode == DUBINS_S)
    {
        new_pose[0] = x + length / max_curv * cos(yaw);
        new_pose[1] = y + length / max_curv * sin(yaw);
        new_pose[2] = yaw;
    }
    else if (mode == DUBINS_L)
    {
        new_pose[0] = x + (sin(yaw + length) - sin(yaw)) / max_curv;
        new_pose[1] = y - (cos(yaw + length) - cos(yaw)) / max_curv;
        new_pose[2] = yaw + length;
    }
    else if (mode == DUBINS_R)
    {
        new_pose[0] = x - (sin(yaw - length) - sin(yaw)) / max_curv;
        new_pose[1] = y + (cos(yaw - length) - cos(yaw)) / max_curv;
        new_pose[2] = yaw - length;
    }
    else
        printf("Error Mode!");
}

/**
 * @brief 内插dubins路径点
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
void InterpPath(double path_x[], double path_y[], double path_yaw[], const int mode[], int mode_l, double length[], double step, double max_curv)
{
    int i = 0;
    for (int j = 0; j < mode_l; j++)
    {
        int m;
        m = mode[j];
        double seg_length = length[j];
        // 三种运动节点
        double d_l = seg_length > 0.0 ? step : -step;
        double x = path_x[i];
        double y = path_y[i];
        double yaw = path_yaw[i];
        double init_pose[3] = {x, y, yaw};
        // 对每段内插路径点
        double l = d_l;
        double inter_pose[3];
        while (fabs(l) <= fabs(seg_length))
        {
            i += 1;
            NewPoseGet(m, l, max_curv, init_pose, inter_pose);
            path_x[i] = inter_pose[0], path_y[i] = inter_pose[1], path_yaw[i] = inter_pose[2];
            l += d_l;
        }
        i += 1;
        NewPoseGet(m, seg_length, max_curv, init_pose, inter_pose);
        path_x[i] = inter_pose[0], path_y[i] = inter_pose[1], path_yaw[i] = inter_pose[2];
    }
}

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
 * @param best_cost dubins路径总长度
 * @param max_curv 最大曲率
 * @param filename 要写入的文件名
*/
void ConvertToWorld(double path_x[], double path_y[], double path_yaw[], double sx, double sy, 
                    int points_num, double theta, double best_cost, double max_curv, const char *filename)
{
    // 忽略没有用到的点
    int len = 0;
    double *point_y = &path_y[5]; // 从初始点后面几个时刻开始
    point_y = find(point_y, points_num - 5, 0.0, &len);
    len += 5; // 是从第5个点开始，所以长度加5

    // 创建旋转矩阵
    double R[3][3] = {
        {cos(theta), -sin(theta), 0},
        {sin(theta), cos(theta), 0},
        {0, 0, 1}};

    FILE *file = fopen(filename, "a"); // 以追加模式打开文件
    if (file == NULL) 
    {
        printf("无法打开文件 %s\n", filename);
        return;
    }

    // FILE *file;
    // file = fopen("output_elongation.txt", "w"); // 打开文件用于写内容

    double path[3][len];

    // 将坐标变换为原来的坐标
    for (size_t i = 0; i < len; i++)
    {
        double temp[3][1] = {path_x[i], path_y[i], path_yaw[i]};
        double result[3][1];
        MatrixMulti(&R[0][0], &temp[0][0], 3, 1, 3, &result[0][0]);
        path[0][i] = result[0][0] + sx;
        path[1][i] = result[1][0] + sy;
        path[2][i] = mod2pi(result[2][0] + theta);
        if (file != NULL)
        {
            fprintf(file, "%f %f %f\n", path[0][i], path[1][i], path[2][i]); // 写入文件
        }
    }
    fclose(file); // 关闭文件
}

/**
 * @brief 生成dubins路径
 * @author xzr 2025-01-04 
 * @param start 出发点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @param step 步长
 * @param filename 要写入的文件名
 * @return best_cost dubins路径代价,注意是除以转弯半径后的
*/
double PathGen(double start[3], double goal[3], double max_curv, double step, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // LRL 
    // int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_R, DUBINS_L};
    // double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    // LRL_GET(alpha, beta, dist, best_mode, best_length);
    // double best_cost = sum(best_length, 3);

    // RLR
    // int Mode[3], best_mode[3] = {DUBINS_R, DUBINS_L, DUBINS_R};
    // double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    // RLR_GET(alpha, beta, dist, best_mode, best_length);
    // double best_cost = sum(best_length, 3);

    // RSR
    // int Mode[3], best_mode[3] = {DUBINS_R, DUBINS_S, DUBINS_R};
    // double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    // RSR_GET(alpha, beta, dist, best_mode, best_length);
    // double best_cost = sum(best_length, 3);

    // LSR
    // int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_R};
    // double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    // LSR_GET(alpha, beta, dist, best_mode, best_length);
    // double best_cost = sum(best_length, 3);

    // RSL
    // int Mode[3], best_mode[3] = {DUBINS_R, DUBINS_S, DUBINS_L};
    // double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    // RSL_GET(alpha, beta, dist, best_mode, best_length);
    // double best_cost = sum(best_length, 3);

    // LSL
    // int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    // double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    // LSL_GET(alpha, beta, dist, best_mode, best_length);
    // double best_cost = sum(best_length, 3);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 内插路径点
    int points_num = (int)(best_cost / max_curv / step) * 1.1;
    double path_x[points_num], path_y[points_num], path_yaw[points_num];
    memset(path_x,0,sizeof(path_x));   //对数组进行初始化
    memset(path_y,0,sizeof(path_y));   
    memset(path_yaw,0,sizeof(path_yaw));   
    path_yaw[0] = alpha;
    int mode_v[3] = {best_mode[0], best_mode[1], best_mode[2]};
    double length_v[3] = {best_length[0], best_length[1], best_length[2]};
    int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
    InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

    // 忽略没有用到的点
    int len = 0;
    double *point_y = &path_y[5]; // 从初始点后面几个时刻开始
    point_y = find(point_y, points_num - 5, 0.0, &len);
    len += 5; // 是从第5个点开始，所以长度加5

    // 创建旋转矩阵
    double R[3][3] = {
    {cos(theta), -sin(theta), 0},
    {sin(theta), cos(theta), 0},
    {0, 0, 1}
   };

    // char filename[10];
    // sprintf(filename, "output%d.txt", num);
    // FILE *file1;
    // file1 = fopen(filename, "w"); // 打开文件用于写内容

    FILE *file;
    file = fopen(filename, "a"); // 打开文件用于写内容

    double path[3][len];

    // 将坐标变换为原来的坐标
    for (size_t i = 0; i < len; i++)
    {
        double temp[3][1] = {path_x[i], path_y[i], path_yaw[i]};
        double result[3][1];
        MatrixMulti(&R[0][0], &temp[0][0], 3, 1, 3, &result[0][0]);
        path[0][i] = result[0][0] + sx; path[1][i] = result[1][0] + sy; path[2][i] = mod2pi(result[2][0] + theta);
        if (file != NULL)
        {
            fprintf(file, "%f %f %f\n", path[0][i], path[1][i], path[2][i]); // 写入文件
            // fprintf(file1, "%f %f %f\n", path[0][i], path[1][i], path[2][i]); // 写入文件
        }
    }
    fclose(file);                     // 关闭文件

    return best_cost;
}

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
                double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_l, double exp_r)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};                                              
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);
    
    // 碰撞检测
    if (chk_dubins_collision(best_mode, best_length, max_curv, start, poly, shape_count, seg_counts, exp_l, exp_r))
    {
        printf("Collision!\n");
        return 1;
    }
    printf("No Collision!\n");
    return 0;
}

/**
 * @brief 判断增长的路径类型
 * @author xzr 2025-03-08 
 * @param start 起始点
 * @param goal 目标点
 * @param max_curv 最大曲率
 * @return 增长的路径类型
*/
int elong_judge(double start[], double goal[], double max_curv)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};                                              
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 判断增长的类型
    int ElongFlag = INVALID;
    if (best_length[0] == DUBINS_NONE || best_length[1] == DUBINS_NONE || best_length[2] == DUBINS_NONE)
    {
        printf("Wrong mode!\n");
        return ElongFlag;
    }
    else if ((best_mode[0] == DUBINS_L && best_mode[1] == DUBINS_R && best_mode[2] == DUBINS_L) ||
             (best_mode[0] == DUBINS_R && best_mode[1] == DUBINS_L && best_mode[2] == DUBINS_R))
    {
        ElongFlag = CCC;
    }
    else
    {
        // 计算左右切圆圆心位置
        // 计算起始和结束垂直方向向量
        double vec_s[2] = {cos(start[2]), sin(start[2])};
        double vec_g[2] = {cos(goal[2]), sin(goal[2])};
        double per_vec_s[2] = {vec_s[1], -vec_s[0]};
        double per_vec_g[2] = {vec_g[1], -vec_g[0]};
        // 起始左右切圆圆心位置
        double circle_start_l[2], circle_start_r[2], circle_goal_l[2], circle_goal_r[2];
        for (int i = 0; i < 2; i++)
        {
            circle_start_l[i] = start[i] - per_vec_s[i] / max_curv;
            circle_start_r[i] = start[i] + per_vec_s[i] / max_curv;

            circle_goal_l[i] = goal[i] - per_vec_g[i] / max_curv;
            circle_goal_r[i] = goal[i] + per_vec_g[i] / max_curv;
        }
        double dist_l = hypot(circle_start_l[0] - circle_goal_l[0], circle_start_l[1] - circle_goal_l[1]);
        double dist_r = hypot(circle_start_r[0] - circle_goal_r[0], circle_start_r[1] - circle_goal_r[1]);

        if (best_length[0] >= M_PI)
        {
            ElongFlag = O1;
        }
        else if (best_length[2] >= M_PI)
        {
            ElongFlag = O2;
        }
        else if (best_length[1] >= 4)
        {
            ElongFlag = O3;
        }
        else if (dist_r >= 4 / max_curv)
        {
            ElongFlag = O4;
        }
        else if (dist_l >= 4 / max_curv)
        {
            ElongFlag = O5;
        }
        else
        {
            ElongFlag = O6;
        }
    }
    return ElongFlag;
}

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
double min_curv(double start[], double goal[], int min_mode[], double min_length[], double max_curv)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    int temp_mode[3], best_mode[3];
    double temp_length[3], best_length[3];
    double cost;
    double min_cost = Best_Curve(alpha, beta, dist, temp_mode, temp_length, best_length, best_mode) + 2 * M_PI;

    LRL_GET(alpha, beta, dist, temp_mode, temp_length);
    if (temp_length[0] != DUBINS_NONE)
    {
        cost = fabs(temp_length[0]) + fabs(temp_length[1]) + fabs(temp_length[2]);
        if (cost < min_cost)
        {
            min_length[0] = temp_length[0];
            min_length[1] = temp_length[1];
            min_length[2] = temp_length[2];
            min_mode[0] = temp_mode[0];
            min_mode[1] = temp_mode[1];
            min_mode[2] = temp_mode[2];
            min_cost = cost;
        }
        printf("LRL Cost: %f\n", cost);
    }

    RLR_GET(alpha, beta, dist, temp_mode, temp_length);
    if (temp_length[0] != DUBINS_NONE)
    {
        cost = fabs(temp_length[0]) + fabs(temp_length[1]) + fabs(temp_length[2]);
        if (cost < min_cost)
        {
            min_length[0] = temp_length[0];
            min_length[1] = temp_length[1];
            min_length[2] = temp_length[2];
            min_mode[0] = temp_mode[0];
            min_mode[1] = temp_mode[1];
            min_mode[2] = temp_mode[2];
            min_cost = cost;
        }
        printf("RLR Cost: %f\n", cost);
    }

    if ((best_mode[0] != DUBINS_R) || (best_mode[1] != DUBINS_S) || (best_mode[2] != DUBINS_R))
    {
        RSR_GET(alpha, beta, dist, temp_mode, temp_length);
        if (temp_length[0] != DUBINS_NONE)
        {
            cost = fabs(temp_length[0]) + fabs(temp_length[1]) + fabs(temp_length[2]);
            if (cost < min_cost)
            {
                min_length[0] = temp_length[0];
                min_length[1] = temp_length[1];
                min_length[2] = temp_length[2];
                min_mode[0] = temp_mode[0];
                min_mode[1] = temp_mode[1];
                min_mode[2] = temp_mode[2];
                min_cost = cost;
            }
            printf("RSR Cost: %f\n", cost);
        }
    }

    if ((best_mode[0] != DUBINS_R) || (best_mode[1] != DUBINS_S) || (best_mode[2] != DUBINS_L))
    {
        RSL_GET(alpha, beta, dist, temp_mode, temp_length);
        if (temp_length[0] != DUBINS_NONE)
        {
            cost = fabs(temp_length[0]) + fabs(temp_length[1]) + fabs(temp_length[2]);
            if (cost < min_cost)
            {
                min_length[0] = temp_length[0];
                min_length[1] = temp_length[1];
                min_length[2] = temp_length[2];
                min_mode[0] = temp_mode[0];
                min_mode[1] = temp_mode[1];
                min_mode[2] = temp_mode[2];
                min_cost = cost;
            }
            printf("RSL Cost: %f\n", cost);
        }
    }

    if ((best_mode[0] != DUBINS_L) || (best_mode[1] != DUBINS_S) || (best_mode[2] != DUBINS_R))
    {
        LSR_GET(alpha, beta, dist, temp_mode, temp_length);
        if (temp_length[0] != DUBINS_NONE)
        {
            cost = fabs(temp_length[0]) + fabs(temp_length[1]) + fabs(temp_length[2]);
            if (cost < min_cost)
            {
                min_length[0] = temp_length[0];
                min_length[1] = temp_length[1];
                min_length[2] = temp_length[2];
                min_mode[0] = temp_mode[0];
                min_mode[1] = temp_mode[1];
                min_mode[2] = temp_mode[2];
                min_cost = cost;
            }
            printf("LSR Cost: %f\n", cost);
        }
    }

    if ((best_mode[0] != DUBINS_L) || (best_mode[1] != DUBINS_S) || (best_mode[2] != DUBINS_L))
    {
        LSL_GET(alpha, beta, dist, temp_mode, temp_length);
        if (temp_length[0] != DUBINS_NONE)
        {
            cost = fabs(temp_length[0]) + fabs(temp_length[1]) + fabs(temp_length[2]);
            if (cost < min_cost)
            {
                min_length[0] = temp_length[0];
                min_length[1] = temp_length[1];
                min_length[2] = temp_length[2];
                min_mode[0] = temp_mode[0];
                min_mode[1] = temp_mode[1];
                min_mode[2] = temp_mode[2];
                min_cost = cost;
            }
            printf("LSL Cost: %f\n", cost);
        }
    }

    if (min_cost == DBL_MAX)
    {
        printf("路径生成失败");
        return min_cost;
    }
    printf("Min Mode: %d, %d, %d\n", min_mode[0], min_mode[1], min_mode[2]);
    printf("Min Cost: %f\n", min_cost);

    return min_cost;
}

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
void elong_ccc(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};                                              
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    int mode_v[7] = {best_mode[0], best_mode[1], DUBINS_S, best_mode[1], DUBINS_S, best_mode[1], best_mode[2]};
    // 要注意这里内插的长度是不算半径的！
    double length_v[7] = {best_length[0], (best_length[1] - M_PI) / 2, l / 2, M_PI, l / 2, (best_length[1] - M_PI) / 2, best_length[2]};
    int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
    double sum_length = sum(length_v, mode_l);
    printf("elongation length: %.5f\n", sum_length / max_curv);

    // 内插路径点
    int points_num = (int)(sum_length/ max_curv / step) * 1.1;
    double path_x[points_num], path_y[points_num], path_yaw[points_num];
    memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
    memset(path_y, 0, sizeof(path_y));
    memset(path_yaw, 0, sizeof(path_yaw));
    path_yaw[0] = alpha;
    InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);
    
    // 转换坐标点
    ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

    printf("Before elongation: %.5f\n", best_cost / max_curv);
}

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
void elong_o1(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    int mode_v[6] = {best_mode[0], DUBINS_S, best_mode[0], DUBINS_S, best_mode[1], best_mode[2]};
    // 要注意这里内插的长度是不算半径的！
    double length_v[6] = {best_length[0] - M_PI, l / 2, M_PI, l / 2, best_length[1], best_length[2]};
    int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
    double sum_length = sum(length_v, mode_l);
    printf("elongation length: %.5f\n", sum_length / max_curv);

    // 内插路径点
    int points_num = (int)(sum_length / max_curv / step) * 1.1;
    double path_x[points_num], path_y[points_num], path_yaw[points_num];
    memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
    memset(path_y, 0, sizeof(path_y));
    memset(path_yaw, 0, sizeof(path_yaw));
    path_yaw[0] = alpha;
    InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

    // 转换坐标点
    ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

    printf("Before elongation: %.5f\n", best_cost / max_curv);
}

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
void elong_o2(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    int mode_v[6] = {best_mode[0], best_mode[1], DUBINS_S, best_mode[2], DUBINS_S, best_mode[2]};
    // 要注意这里内插的长度是不算半径的！
    double length_v[6] = {best_length[0], best_length[1], l / 2, M_PI, l / 2, best_length[2] - M_PI};
    int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
    double sum_length = sum(length_v, mode_l);
    printf("elongation length: %.5f\n", sum_length / max_curv);

    // 内插路径点
    int points_num = (int)(sum_length / max_curv / step) * 1.1;
    double path_x[points_num], path_y[points_num], path_yaw[points_num];
    memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
    memset(path_y, 0, sizeof(path_y));
    memset(path_yaw, 0, sizeof(path_yaw));
    path_yaw[0] = alpha;
    InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

    // 转换坐标点
    ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

    printf("Before elongation: %.5f\n", best_cost / max_curv);
}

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
void elong_o3(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 寻找合适的圆弧角度和直线长度,角度每次增长1°
    // 不能显式分析出角度与直线长度关系，通过搜索有误差
    double gama = 0.05 * M_PI / 180, La = 0, L = 0;
    for (size_t j = 0; j < 1800; j++)
    {
        La = (l + best_length[1]) / 2 - 2 * gama;
        // La = (l / 2 - 2 * (gama - sin(gama))) / (1 - cos(gama));
        L = La * cos(gama) + 2 * sin(gama);
        if (fabs(best_length[1] - 2 * L) / max_curv <= 0.05) // 增长后的直线长度≤原长
        // if (2 * L - best_length[1] / max_curv <= 0.5 && fabs(4 * gama + 2 * La - 2 * L - l) / max_curv <= 1) // 增长后的直线长度≤原长
        {
            break;
        }
        gama += 0.05 * M_PI / 180;
    }

    // 特殊情况，gama＝90°
    if (gama > 89 * M_PI / 180)
    {
        // 第二段可以是左转也可以是右转,对应的第四段方向相反（将第二段直线换成曲线）
        int mode_v[8] = {best_mode[0], DUBINS_L, DUBINS_S, DUBINS_R, DUBINS_S, DUBINS_L, DUBINS_S, best_mode[2]};
        // 要注意这里内插的长度是不算半径的！
        double length_v[8] = {best_length[0], M_PI / 2, (l + 4 - 2 * M_PI) / 2, M_PI, (l + 4 - 2 * M_PI) / 2, M_PI / 2, best_length[1] - 4, best_length[2]};
        int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
        double sum_length = sum(length_v, mode_l);
        printf("elongation length: %.5f\n", sum_length / max_curv);

        // 内插路径点
        int points_num = (int)(sum_length / max_curv / step) * 1.1;
        double path_x[points_num], path_y[points_num], path_yaw[points_num];
        memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
        memset(path_y, 0, sizeof(path_y));
        memset(path_yaw, 0, sizeof(path_yaw));
        path_yaw[0] = alpha;
        InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

        // 转换坐标点
        ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

        printf("Before elongation: %.5f\n", best_cost / max_curv);
    }
    else
    {
        // 第二段可以是左转也可以是右转,对应的第四段方向相反（将第二段直线换成曲线）
        int mode_v[8] = {best_mode[0], DUBINS_L, DUBINS_S, DUBINS_R, DUBINS_S, DUBINS_L, DUBINS_S, best_mode[2]};
        // 要注意这里内插的长度是不算半径的！
        double length_v[8] = {best_length[0], gama, La, 2 * gama, La, gama, best_length[1] - 2 * L, best_length[2]};
        int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
        double sum_length = sum(length_v, mode_l);
        printf("elongation length: %.5f\n", sum_length / max_curv);

        // 内插路径点
        int points_num = (int)(sum_length / max_curv / step) * 1.1;
        double path_x[points_num], path_y[points_num], path_yaw[points_num];
        memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
        memset(path_y, 0, sizeof(path_y));
        memset(path_yaw, 0, sizeof(path_yaw));
        path_yaw[0] = alpha;
        InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

        // 转换坐标点
        ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

        printf("Before elongation: %.5f\n", best_cost / max_curv);
    }
}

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
void elong_o3_dir(double start[3], double goal[3], double max_curv, double step, 
                double l, const char *filename, int elon_dir)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 寻找合适的圆弧角度和直线长度,角度每次增长1°
    // 不能显式分析出角度与直线长度关系，通过搜索有误差
    double gama = 0.05 * M_PI / 180, La = 0, L = 0;
    for (size_t j = 0; j < 1800; j++)
    {
        La = (l + best_length[1]) / 2 - 2 * gama;
        // La = (l / 2 - 2 * (gama - sin(gama))) / (1 - cos(gama));
        L = La * cos(gama) + 2 * sin(gama);
        if (fabs(best_length[1] - 2 * L) / max_curv <= 0.05) // 增长后的直线长度≤原长
        // if (2 * L - best_length[1] / max_curv <= 0.5 && fabs(4 * gama + 2 * La - 2 * L - l) / max_curv <= 1) // 增长后的直线长度≤原长
        {
            break;
        }
        gama += 0.05 * M_PI / 180;
    }

    int mode_v[8] = {10};
    // 特殊情况，gama＝90°
    if (gama > 89 * M_PI / 180)
    {
        // 根据 elon_dir 确定增长方向
        if (elon_dir == ELON_L)
        {
            mode_v[0] = best_mode[0];
            mode_v[1] = DUBINS_L;
            mode_v[2] = DUBINS_S;
            mode_v[3] = DUBINS_R;
            mode_v[4] = DUBINS_S;
            mode_v[5] = DUBINS_L;
            mode_v[6] = DUBINS_S;
            mode_v[7] = best_mode[2];
        }
        else if (elon_dir == ELON_R)
        {
            mode_v[0] = best_mode[0];
            mode_v[1] = DUBINS_R;
            mode_v[2] = DUBINS_S;
            mode_v[3] = DUBINS_L;
            mode_v[4] = DUBINS_S;
            mode_v[5] = DUBINS_R;
            mode_v[6] = DUBINS_S;
            mode_v[7] = best_mode[2];
        }
        else
        {
            printf("Wrong elongation direction!");
        }
        
        // 要注意这里内插的长度是不算半径的！
        double length_v[8] = {best_length[0], M_PI / 2, (l + 4 - 2 * M_PI) / 2, M_PI, (l + 4 - 2 * M_PI) / 2, M_PI / 2, best_length[1] - 4, best_length[2]};
        int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
        double sum_length = sum(length_v, mode_l);
        printf("elongation length: %.5f\n", sum_length / max_curv);

        // 内插路径点
        int points_num = (int)(sum_length / max_curv / step) * 1.1;
        double path_x[points_num], path_y[points_num], path_yaw[points_num];
        memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
        memset(path_y, 0, sizeof(path_y));
        memset(path_yaw, 0, sizeof(path_yaw));
        path_yaw[0] = alpha;
        InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

        // 转换坐标点
        ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

        printf("Before elongation: %.5f\n", best_cost / max_curv);
    }
    else
    {
        // 根据 elon_dir 确定增长方向
        if (elon_dir == ELON_L)
        {
            mode_v[0] = best_mode[0];
            mode_v[1] = DUBINS_L;
            mode_v[2] = DUBINS_S;
            mode_v[3] = DUBINS_R;
            mode_v[4] = DUBINS_S;
            mode_v[5] = DUBINS_L;
            mode_v[6] = DUBINS_S;
            mode_v[7] = best_mode[2];
        }
        else if (elon_dir == ELON_R)
        {
            mode_v[0] = best_mode[0];
            mode_v[1] = DUBINS_R;
            mode_v[2] = DUBINS_S;
            mode_v[3] = DUBINS_L;
            mode_v[4] = DUBINS_S;
            mode_v[5] = DUBINS_R;
            mode_v[6] = DUBINS_S;
            mode_v[7] = best_mode[2];
        }
        else
        {
            printf("Wrong elongation direction!");
        }
        // 要注意这里内插的长度是不算半径的！
        double length_v[8] = {best_length[0], gama, La, 2 * gama, La, gama, best_length[1] - 2 * L, best_length[2]};
        int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
        double sum_length = sum(length_v, mode_l);
        printf("elongation length: %.5f\n", sum_length / max_curv);

        // 内插路径点
        int points_num = (int)(sum_length / max_curv / step) * 1.1;
        double path_x[points_num], path_y[points_num], path_yaw[points_num];
        memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
        memset(path_y, 0, sizeof(path_y));
        memset(path_yaw, 0, sizeof(path_yaw));
        path_yaw[0] = alpha;
        InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

        // 转换坐标点
        ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

        printf("Before elongation: %.5f\n", best_cost / max_curv);
    }
}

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
void elong_o4(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 寻找合适的角度gama和直线长度Ls
    double gama = 0;
    for (size_t i = 0; i <= 90; i++)
    {
        double Ls = l / 20;
        // 可以通过调节j的大小来调节增长的方向
        for (size_t j = 0; j < 10; j++)
        {
            double inter_pose1[3], inter_pose2[3];
            NewPoseGet(DUBINS_R, gama, max_curv, start, inter_pose1);
            NewPoseGet(DUBINS_S, Ls, max_curv, inter_pose1, inter_pose2);

            // 坐标变换
            double theta1 = mod2pi(atan2(goal[1] - inter_pose2[1], goal[0] - inter_pose2[0]));
            double dist1 = hypot(goal[1] - inter_pose2[1], goal[0] - inter_pose2[0]) * max_curv;
            double alpha1 = mod2pi(inter_pose2[2] - theta1);
            double beta1 = mod2pi(goal[2] - theta1);

            int Mode1[3], best_mode1[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
            double DubinsLength1[3], best_length1[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};

            double cost = Best_Curve(alpha1, beta1, dist1, Mode1, DubinsLength1, best_length1, best_mode1);

            if (fabs(gama + Ls + cost - best_cost - l) / max_curv <= 0.1)
            {
                // 生成最后的路径
                int mode_v[5] = {DUBINS_R, DUBINS_S, best_mode1[0], best_mode1[1], best_mode1[2]};
                // 要注意这里内插的长度是不算半径的！
                double length_v[5] = {gama, Ls, best_length1[0], best_length1[1], best_length1[2]};
                int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
                double sum_length = sum(length_v, mode_l);
                printf("elongation length: %.5f\n", sum_length / max_curv);

                // 内插路径点
                int points_num = (int)(sum_length / max_curv / step) * 1.1;
                double path_x[points_num], path_y[points_num], path_yaw[points_num];
                memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
                memset(path_y, 0, sizeof(path_y));
                memset(path_yaw, 0, sizeof(path_yaw));
                path_yaw[0] = alpha;
                InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

                // 转换坐标点
                ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

                printf("Before elongation: %.5f\n", best_cost / max_curv);
                return;
            }
            Ls += l / 20;
        }
        gama += 1 * M_PI / 180;
    }
    printf("can't elongation!\n");
    double cost_copy = PathGen(start, goal, max_curv, step, filename);     // 用原本dubins曲线进行连接
}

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
void elong_o5(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);


    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 与o4类似，只是方向不同
    // 寻找合适的角度gama和直线长度Ls
    double gama = 0;
    for (size_t i = 0; i <= 45; i++)
    {
        double Ls = l / 20;
        // 可以通过调节j的最大值来调节增长的方向
        for (size_t j = 0; j < 10; j++)
        {
            double inter_pose1[3], inter_pose2[3];
            NewPoseGet(DUBINS_L, gama, max_curv, start, inter_pose1);
            NewPoseGet(DUBINS_S, Ls, max_curv, inter_pose1, inter_pose2);

            // 坐标变换
            double theta1 = mod2pi(atan2(goal[1] - inter_pose2[1], goal[0] - inter_pose2[0]));
            double dist1 = hypot(goal[1] - inter_pose2[1], goal[0] - inter_pose2[0]) * max_curv;
            double alpha1 = mod2pi(inter_pose2[2] - theta1);
            double beta1 = mod2pi(goal[2] - theta1);

            int Mode1[3], best_mode1[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
            double DubinsLength1[3], best_length1[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};

            double cost = Best_Curve(alpha1, beta1, dist1, Mode1, DubinsLength1, best_length1, best_mode1);

            if (fabs(gama + Ls + cost - best_cost - l) / max_curv <= 0.1)
            {
                // 生成最后的路径
                int mode_v[5] = {DUBINS_L, DUBINS_S, best_mode1[0], best_mode1[1], best_mode1[2]};
                // 要注意这里内插的长度是不算半径的！
                double length_v[5] = {gama, Ls, best_length1[0], best_length1[1], best_length1[2]};
                int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
                double sum_length = sum(length_v, mode_l);
                printf("elongation length: %.5f\n", sum_length / max_curv);

                // 内插路径点
                int points_num = (int)(sum_length / max_curv / step) * 1.1;
                double path_x[points_num], path_y[points_num], path_yaw[points_num];
                memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
                memset(path_y, 0, sizeof(path_y));
                memset(path_yaw, 0, sizeof(path_yaw));
                path_yaw[0] = alpha;
                InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

                // 转换坐标点
                ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

                printf("Before elongation: %.5f\n", best_cost / max_curv);
                return;
            }
            Ls += l / 20;
        }
        gama += 2 * M_PI / 180;
    }
    printf("can't elongation!\n");
    double cost_copy = PathGen(start, goal, max_curv, step, filename);
}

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
void elong_o6(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 计算l1和l2
    int mode_o6[3];
    double length_o6[3];
    double l1, l2;
    double ls_LRL, ls_RLR;
    LRL_GET2(alpha, beta, dist, mode_o6, length_o6);
    ls_LRL = sum(length_o6, 3);
    RLR_GET2(alpha, beta, dist, mode_o6, length_o6);
    ls_RLR = sum(length_o6, 3);
    l1 = ls_LRL > ls_RLR ? ls_LRL : ls_RLR;

    int min_mode[3];
    double min_length[3];
    l2 = min_curv(start, goal, min_mode, min_length, max_curv);
    
    // 当增长长度在[lm, l1]之间，误差不超过0.5以内认为可以增长
    if ((best_cost + l) / max_curv <= l1 / max_curv + 0.5)
    {
        if (l1 == ls_LRL)
        {
            // 寻找合适的gama
            double gama = 0;
            for (size_t i = 0; i < 90; i++)
            {
                // 世界坐标系
                double inter_pose1[3];
                NewPoseGet(DUBINS_L, gama, max_curv, start, inter_pose1);
    
                // 坐标变换
                double theta1 = mod2pi(atan2(goal[1] - inter_pose1[1], goal[0] - inter_pose1[0]));
                double dist1 = hypot(goal[1] - inter_pose1[1], goal[0] - inter_pose1[0]) * max_curv;
                double alpha1 = mod2pi(inter_pose1[2] - theta1);
                double beta1 = mod2pi(goal[2] - theta1);
    
                int Mode1[3], best_mode1[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
                double DubinsLength1[3], best_length1[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    
                double cost = Best_Curve(alpha1, beta1, dist1, Mode1, DubinsLength1, best_length1, best_mode1);

                if (fabs(gama + cost - best_cost - l) / max_curv <= 0.1)
                {
                    // 生成最后的路径
                    int mode_v[4] = {DUBINS_L, best_mode1[0], best_mode1[1], best_mode1[2]};
                    // 要注意这里内插的长度是不算半径的！
                    double length_v[4] = {gama, best_length1[0], best_length1[1], best_length1[2]};
                    int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
                    double sum_length = sum(length_v, mode_l);
                    printf("elongation length: %.5f\n", sum_length / max_curv);

                    // 内插路径点
                    int points_num = (int)(sum_length / max_curv / step) * 1.1;
                    double path_x[points_num], path_y[points_num], path_yaw[points_num];
                    memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
                    memset(path_y, 0, sizeof(path_y));
                    memset(path_yaw, 0, sizeof(path_yaw));
                    path_yaw[0] = alpha;
                    InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

                    // 转换坐标点
                    ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

                    printf("Before elongation: %.5f\n", best_cost / max_curv);
                    return;
                }
                gama += 1 * M_PI / 180; 
            }
            printf("can't elongation!\n");
            double cost_copy = PathGen(start, goal, max_curv, step, filename);
            return;
        }
        else    // RLR
        {
            // 寻找合适的gama
            double gama = 0;
            for (size_t i = 0; i < 90; i++)
            {
                // 注意这里是世界坐标系
                double inter_pose1[3];
                NewPoseGet(DUBINS_R, gama, max_curv, start, inter_pose1);

                // 坐标变换
                double theta1 = mod2pi(atan2(goal[1] - inter_pose1[1], goal[0] - inter_pose1[0]));
                double dist1 = hypot(goal[1] - inter_pose1[1], goal[0] - inter_pose1[0]) * max_curv;
                double alpha1 = mod2pi(inter_pose1[2] - theta1);
                double beta1 = mod2pi(goal[2] - theta1);

                int Mode1[3], best_mode1[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
                double DubinsLength1[3], best_length1[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};

                double cost = Best_Curve(alpha1, beta1, dist1, Mode1, DubinsLength1, best_length1, best_mode1);

                if (fabs(gama + cost - best_cost - l) / max_curv <= 0.1)
                {
                    // 生成最后的路径
                    int mode_v[4] = {DUBINS_R, best_mode1[0], best_mode1[1], best_mode1[2]};
                    // 要注意这里内插的长度是不算半径的！
                    double length_v[4] = {gama, best_length1[0], best_length1[1], best_length1[2]};
                    int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
                    double sum_length = sum(length_v, mode_l);
                    printf("elongation length: %.5f\n", sum_length / max_curv);

                    // 内插路径点
                    int points_num = (int)(sum_length / max_curv / step) * 1.1;
                    double path_x[points_num], path_y[points_num], path_yaw[points_num];
                    memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
                    memset(path_y, 0, sizeof(path_y));
                    memset(path_yaw, 0, sizeof(path_yaw));
                    path_yaw[0] = alpha;
                    InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

                    // 转换坐标点
                    ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

                    printf("Before elongation: %.5f\n", best_cost / max_curv);
                    return;
                }
                gama += 1 * M_PI / 180;
            }
            printf("can't elongation!\n");
            double cost_copy = PathGen(start, goal, max_curv, step, filename);
            return;
        }
    }
    // 当增长长度在[l2, ∞]之间，误差在0.5以内认为可以增长
    else if ((best_cost + l) / max_curv >= l2 / max_curv - 0.5)
    {
        // CCC类型
        if ((min_mode[0] == DUBINS_R && min_mode[1] == DUBINS_L && min_mode[2] == DUBINS_R) || 
            (min_mode[0] == DUBINS_L && min_mode[1] == DUBINS_R && min_mode[2] == DUBINS_L))
        {
            int mode_v[7] = {min_mode[0], min_mode[1], DUBINS_S, min_mode[1], DUBINS_S, min_mode[1], min_mode[2]};
            // 要注意这里内插的长度是不算半径的！
            double length_v[7] = {min_length[0], (min_length[1] - M_PI) / 2, (best_cost + l - l2) / 2, M_PI, (best_cost + l - l2) / 2, (min_length[1] - M_PI) / 2, min_length[2]};
            int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
            double sum_length = sum(length_v, mode_l);
            printf("elongation length: %.5f\n", sum_length / max_curv);

            // 内插路径点
            int points_num = (int)(sum_length / max_curv / step) * 1.1;
            double path_x[points_num], path_y[points_num], path_yaw[points_num];
            memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
            memset(path_y, 0, sizeof(path_y));
            memset(path_yaw, 0, sizeof(path_yaw));
            path_yaw[0] = alpha;
            InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

            // 转换坐标点
            ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

            printf("Before elongation: %.5f\n", best_cost / max_curv);
            return;
        }
        // CSC类型
        else if ((min_mode[0] == DUBINS_R && min_mode[1] == DUBINS_S && min_mode[2] == DUBINS_L) || 
                (min_mode[0] == DUBINS_L && min_mode[1] == DUBINS_S && min_mode[2] == DUBINS_R) || 
                (min_mode[0] == DUBINS_L && min_mode[1] == DUBINS_S && min_mode[2] == DUBINS_L) ||
                (min_mode[0] == DUBINS_R && min_mode[1] == DUBINS_S && min_mode[2] == DUBINS_R))
        {
            // 起始圆大于pi，与o1相同
            if (min_length[0] >= M_PI)
            {
                int mode_v[6] = {min_mode[0], DUBINS_S, min_mode[0], DUBINS_S, min_mode[1], min_mode[2]};
                // 要注意这里内插的长度是不算半径的！
                double length_v[6] = {min_length[0] - M_PI, (best_cost + l - l2) / 2, M_PI, (best_cost + l - l2) / 2, min_length[1], min_length[2]};
                int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
                double sum_length = sum(length_v, mode_l);
                printf("elongation length: %.5f\n", sum_length / max_curv);

                // 内插路径点
                int points_num = (int)(sum_length / max_curv / step) * 1.1;
                double path_x[points_num], path_y[points_num], path_yaw[points_num];
                memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
                memset(path_y, 0, sizeof(path_y));
                memset(path_yaw, 0, sizeof(path_yaw));
                path_yaw[0] = alpha;
                InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);
    
                // 转换坐标点
                ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

                printf("Before elongation: %.5f\n", best_cost / max_curv);
                return;
            }
            else    //结束圆大于pi，与o2相同
            {
                int mode_v[6] = {min_mode[0], min_mode[1], DUBINS_S, min_mode[2], DUBINS_S, min_mode[2]};
                // 要注意这里内插的长度是不算半径的！
                double length_v[6] = {min_length[0], min_length[1], (best_cost + l - l2) / 2, M_PI, (best_cost + l - l2) / 2, min_length[2] - M_PI};
                int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
                double sum_length = sum(length_v, mode_l);
                printf("elongation length: %.5f\n", sum_length / max_curv);

                // 内插路径点
                int points_num = (int)(sum_length / max_curv / step) * 1.1;
                double path_x[points_num], path_y[points_num], path_yaw[points_num];
                memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
                memset(path_y, 0, sizeof(path_y));
                memset(path_yaw, 0, sizeof(path_yaw));
                path_yaw[0] = alpha;
                InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);
    
                // 转换坐标点
                ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

                printf("Before elongation: %.5f\n", best_cost / max_curv);
                return;
            } 
        }
        // lm + 2*pi(起始圆先增加2pi)
        else
        {
            int mode_v[7] = {min_mode[0], DUBINS_S, min_mode[0], DUBINS_S, min_mode[0], min_mode[1], min_mode[2]};
            // 要注意这里内插的长度是不算半径的！
            double length_v[7] = {M_PI / 4, (best_cost + l - l2) / 2, M_PI, (best_cost + l - l2) / 2, M_PI / 4 + min_length[0], min_length[1], min_length[2]};
            int mode_l = sizeof(mode_v) / sizeof(mode_v[0]);
            double sum_length = sum(length_v, mode_l);
            printf("elongation length: %.5f\n", sum_length / max_curv);

            // 内插路径点
            int points_num = (int)(sum_length / max_curv / step) * 1.1;
            double path_x[points_num], path_y[points_num], path_yaw[points_num];
            memset(path_x, 0, sizeof(path_x)); // 对数组进行初始化
            memset(path_y, 0, sizeof(path_y));
            memset(path_yaw, 0, sizeof(path_yaw));
            path_yaw[0] = alpha;
            InterpPath(path_x, path_y, path_yaw, mode_v, mode_l, length_v, step, max_curv);

            // 转换坐标点
            ConvertToWorld(path_x, path_y, path_yaw, sx, sy, points_num, theta, best_cost, max_curv, filename);

            printf("Before elongation: %.5f\n", best_cost / max_curv);
        }
    }
    else
    {
        printf("There is no way to elongate!\n");
        double cost_copy = PathGen(start, goal, max_curv, step, filename);
    }
}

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
void Dubins_Elongation(double start[3], double goal[3], double max_curv, double step, double l, const char *filename)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 判断增长的类型
    int ElongFlag = INVALID;
    ElongFlag = elong_judge(start, goal, max_curv);

    // 根据不同的增长类型进行增长
    if (ElongFlag == CCC)
    {
        elong_ccc(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O1)
    {
        elong_o1(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O2)
    {
        elong_o2(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O3)
    {
        elong_o3(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O4)
    {
        elong_o4(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O5)
    {
        elong_o5(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O6)
    {
        elong_o6(start, goal, max_curv, step, l, filename);
        return;
    } 
}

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
void Dubins_Elongation_Dir(double start[3], double goal[3], double max_curv, double step, 
                        double l, const char *filename, int elon_dir)
{
    double sx = start[0], sy = start[1], syaw = start[2];
    double gx = goal[0], gy = goal[1], gyaw = goal[2];

    // 坐标变换
    gx -= sx;
    gy -= sy;
    double theta = mod2pi(atan2(gy, gx));
    double dist = hypot(gx, gy) * max_curv;
    double alpha = mod2pi(syaw - theta);
    double beta = mod2pi(gyaw - theta);

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 判断增长的类型
    int ElongFlag = INVALID;
    ElongFlag = elong_judge(start, goal, max_curv);

    // 根据不同的增长类型进行增长
    if (ElongFlag == CCC)
    {
        elong_ccc(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O1)
    {
        elong_o1(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O2)
    {
        elong_o2(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O3)
    {
        elong_o3_dir(start, goal, max_curv, step, l, filename, elon_dir);
        return;
    }
    else if (ElongFlag == O4)
    {
        elong_o4(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O5)
    {
        elong_o5(start, goal, max_curv, step, l, filename);
        return;
    }
    else if (ElongFlag == O6)
    {
        elong_o6(start, goal, max_curv, step, l, filename);
        return;
    } 
}
