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

#include <collaboration.h>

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
                            double l_max, double elon_step)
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
    double init_pose[3] = {0, 0, alpha};

    // 选择路径最短的类型
    int Mode[3], best_mode[3] = {DUBINS_L, DUBINS_S, DUBINS_L};                                              
    double DubinsLength[3], best_length[3] = {DUBINS_NONE, DUBINS_NONE, DUBINS_NONE};
    double best_cost = Best_Curve(alpha, beta, dist, Mode, DubinsLength, best_length, best_mode);

    // 创建旋转矩阵
    double R[3][3] = {
        {cos(theta), -sin(theta), 0},
        {sin(theta), cos(theta), 0},
        {0, 0, 1}};

    // 一般只用判断增长的三部分dubins曲线即可
    if (elon_type == CCC)
    {
        double l = 0;
        for (size_t i = 0; i < l_max / elon_step; i++)
        {
            // 先找要增长部分的起始点坐标，注意坐标变换
            double inter_pose1[3], inter_pose2[3];
            // 这里长度不算半径
            NewPoseGet(best_mode[0], best_length[0], max_curv, init_pose, inter_pose1);
            NewPoseGet(best_mode[1], (best_length[1] - M_PI) / 2, max_curv, inter_pose1, inter_pose2);
            int mode_v[3] = {DUBINS_S, best_mode[1], DUBINS_S};

            // 注意长度不算半径
            double length_v[3] = {l * max_curv / 2, M_PI, l * max_curv / 2};

            // 坐标转换
            double temp1[3][1] = {inter_pose2[0], inter_pose2[1], inter_pose2[2]};
            double temp2[3][1];
            MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
            temp2[0][0] += sx;
            temp2[1][0] += sy;
            temp2[2][0] = mod2pi(temp2[2][0] + theta);

            // 还要加上起始的偏移位置
            double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};

            if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                return l;
            
            l += elon_step;
        }
        return l;
    }
    else if (elon_type == O1)
    {
        double l = 0;
        for (size_t i = 0; i < l_max / elon_step; i++)
        {
            // 先找要增长部分的起始点坐标
            double inter_pose1[3];
            NewPoseGet(best_mode[0], best_length[0] - M_PI, max_curv, init_pose, inter_pose1);
            int mode_v[3] = {DUBINS_S, best_mode[0], DUBINS_S};
            // 要注意这里的长度是不算半径的！
            double length_v[3] = {l * max_curv / 2, M_PI, l * max_curv / 2};

            // 坐标转换
            double temp1[3][1] = {inter_pose1[0], inter_pose1[1], inter_pose1[2]};
            double temp2[3][1];
            MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
            temp2[0][0] += sx;
            temp2[1][0] += sy;
            temp2[2][0] = mod2pi(temp2[2][0] + theta);

            // 还要加上起始的偏移位置
            double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};

            if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                return l;
            
            l += elon_step;
        }
        return l;
    }
    else if (elon_type == O2)
    {
        double l = 0;
        for (size_t i = 0; i < l_max / elon_step; i++)
        {
            // 先找要增长部分的起始点坐标
            double inter_pose1[3], inter_pose2[3];
            NewPoseGet(best_mode[0], best_length[0], max_curv, init_pose, inter_pose1);
            NewPoseGet(best_mode[1], best_length[1], max_curv, inter_pose1, inter_pose2);
            int mode_v[3] = {DUBINS_S, best_mode[2], DUBINS_S};
            // 要注意这里的长度是不算半径的！
            double length_v[3] = {l * max_curv / 2, M_PI, l * max_curv / 2};

            // 坐标转换
            double temp1[3][1] = {inter_pose2[0], inter_pose2[1], inter_pose2[2]};
            double temp2[3][1];
            MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
            temp2[0][0] += sx;
            temp2[1][0] += sy;
            temp2[2][0] = mod2pi(temp2[2][0] + theta);

            // 还要加上起始的偏移位置
            double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};

            if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                return l;
            
            l += elon_step;
        }
        return l;
    }
    else if (elon_type == O3)
    {
        double l = 0;
        for (size_t i = 0; i < l_max / elon_step; i++)
        {
            // 寻找合适的圆弧角度和直线长度,角度每次增长1°
            double gama = 0, La = 0, L = 0;
            for (size_t j = 0; j <= 90; j++)
            {
                // 注意这里的l是不算半径的！
                La = (l * max_curv + best_length[1]) / 2 - 2 * gama;
                L = La * cos(gama) + 2 * sin(gama);
                if ((2 * L) <= best_length[1] && fabs(4 * gama + 2 * La - 2 * L - l * max_curv) / max_curv <= 1) // 增长后的直线长度≤原长
                {
                    break;
                }
                gama += 1 * M_PI / 180;
            }

            if (gama > 89 * M_PI / 180)
            {
                // 先找要增长部分的起始点坐标
                double inter_pose1[3], inter_pose2[3];
                NewPoseGet(best_mode[0], best_length[0], max_curv, init_pose, inter_pose1);
                NewPoseGet(DUBINS_L, M_PI / 2, max_curv, inter_pose1, inter_pose2);
                int mode_v[3] = {DUBINS_S, DUBINS_R, DUBINS_S};
                // 要注意这里的长度是不算半径的！
                double length_v[3] = {l * max_curv / 2, M_PI, l * max_curv / 2};

                // 坐标转换
                double temp1[3][1] = {inter_pose2[0], inter_pose2[1], inter_pose2[2]};
                double temp2[3][1];
                MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
                temp2[0][0] += sx;
                temp2[1][0] += sy;
                temp2[2][0] = mod2pi(temp2[2][0] + theta);

                // 还要加上起始的偏移位置
                double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};

                if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                    return l;

                l += elon_step;
            }
            else
            {
                // 先找要增长部分的起始点坐标
                double inter_pose1[3], inter_pose2[3];
                NewPoseGet(best_mode[0], best_length[0], max_curv, init_pose, inter_pose1);
                NewPoseGet(DUBINS_L, gama, max_curv, inter_pose1, inter_pose2);
                int mode_v[3] = {DUBINS_S, DUBINS_R, DUBINS_S};
                // 要注意这里的长度是不算半径的！
                double length_v[3] = {La, 2 * gama, La};

                // 坐标转换
                double temp1[3][1] = {inter_pose2[0], inter_pose2[1], inter_pose2[2]};
                double temp2[3][1];
                MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
                temp2[0][0] += sx;
                temp2[1][0] += sy;
                temp2[2][0] = mod2pi(temp2[2][0] + theta);
                
                double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};

                if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                    return l;

                l += elon_step;
            }
        }
        return l;
    }
    else if (elon_type == O4)
    {
        double l = 0;
        for (size_t i = 0; i < l_max / elon_step; i++)
        {
            int find_flag = 0;
            // 寻找合适的角度gama和直线长度Ls
            double gama = 0;
            for (size_t i = 0; i <= 90; i++)
            {
                double Ls = l * max_curv / 20;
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

                    if (fabs(gama + Ls + cost - best_cost - l * max_curv) / max_curv <= 0.1)
                    {
                        // 增长部分起点
                        int mode_v[3] = {DUBINS_S, best_mode1[0], best_mode1[1]};
                        // 要注意这里的长度是不算半径的！
                        double length_v[3] = {Ls, best_length1[0], best_length1[1]};
        
                        // 坐标转换
                        double temp1[3][1] = {inter_pose1[0], inter_pose1[1], inter_pose1[2]};
                        double temp2[3][1];
                        MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
                        temp2[0][0] += sx;
                        temp2[1][0] += sy;
                        temp2[2][0] = mod2pi(temp2[2][0] + theta);
                        
                        double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};
                        if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                            return l;
                        else
                            find_flag++;
                    }
                    if (find_flag > 0)
                        break;
                    else
                        Ls += l * max_curv / 20; 
                }
                if (find_flag > 0)
                    break;
                else
                    gama += 1 * M_PI / 180;
            }
            l += elon_step;
        }
        return l;
    }
    // 跟O4只是方向不同
    else if (elon_type == O5)
    {
        double l = 0;
        for (size_t i = 0; i < l_max / elon_step; i++)
        {
            int find_flag = 0;
            // 寻找合适的角度gama和直线长度Ls
            double gama = 0;
            for (size_t i = 0; i <= 90; i++)
            {
                double Ls = l * max_curv / 20;
                // 可以通过调节j的大小来调节增长的方向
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

                    if (fabs(gama + Ls + cost - best_cost - l * max_curv) / max_curv <= 0.1)
                    {
                        // 增长部分起点
                        int mode_v[3] = {DUBINS_S, best_mode1[0], best_mode1[1]};
                        // 要注意这里的长度是不算半径的！
                        double length_v[3] = {Ls, best_length1[0], best_length1[1]};
        
                        // 坐标转换
                        double temp1[3][1] = {inter_pose1[0], inter_pose1[1], inter_pose1[2]};
                        double temp2[3][1];
                        MatrixMulti(&R[0][0], &temp1[0][0], 3, 1, 3, &temp2[0][0]);
                        temp2[0][0] += sx;
                        temp2[1][0] += sy;
                        temp2[2][0] = mod2pi(temp2[2][0] + theta);
                        
                        double real_pose[3] = {temp2[0][0], temp2[1][0], temp2[2][0]};
                        if (chk_dubins_collision(mode_v, length_v, max_curv, real_pose, poly, shape_count, seg_counts, exp_l, exp_r))
                            return l;
                        else
                            find_flag++;
                    }
                    if (find_flag > 0)
                        break;
                    else
                        Ls += l * max_curv / 20; 
                }
                if (find_flag > 0)
                    break;
                else
                    gama += 1 * M_PI / 180;
            }
            l += elon_step;
        }
        return l;
    }
}