/**
* *********************************************************
*
* @file: chk_line_exp_collision.c
* @brief: 检测扩展线段碰撞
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

#include <chk_collision.h>

/**
 * @brief 线段与多边形线段碰撞检测
 * @author xzr 2025-01-12 
 * @param line 待检测的线段
 * @param crnt_poly 多边形的各个顶点
 * @param seg_count 多边形的边数，不是封闭的，即crnt_poly - 1
 * @return TRUE(1) or FALSE(0)
*/
int chk_line_collision(double line[2][2], double crnt_poly[][2], int seg_count)
{
    double dA[2], dB[seg_count][2], dAdB[seg_count][2];
    double det_AB[seg_count], ua[seg_count], ub[seg_count];

    // 创建线段方向向量
    dA[0] = line[1][0] - line[0][0];     
    dA[1] = line[1][1] - line[0][1];

    // 创建多边形边的方向向量
    for (size_t i = 0; i < seg_count; i++)
    {
        dB[i][0] = crnt_poly[i+1][0] - crnt_poly[i][0];
        dB[i][1] = crnt_poly[i+1][1] - crnt_poly[i][1];
    }

    // 创建多边形各点到线段起始点的方向向量
    for (size_t i = 0; i < seg_count; i++)
    {
        dAdB[i][0] = line[0][0] - crnt_poly[i][0];
        dAdB[i][1] = line[0][1] - crnt_poly[i][1];
    }
    
    double temp1 = 0;
    // 计算A和B向量行列式
    for (size_t i = 0; i < seg_count; i++)
    {
        det(dA, dB[i], &det_AB[i]);
        temp1 += abs(det_AB[i]);
    }

    // 线段与所有多边形的边平行，即接近于0，考虑计算误差
    if (temp1 < 1e-9)
        return 0;
    

    // 参数化直线方程
    for (size_t i = 0; i < seg_count; i++)
    {
        det(dB[i], dAdB[i], &ua[i]);
        det(dA, dAdB[i], &ub[i]);
        ua[i] /= det_AB[i];
        ub[i] /= det_AB[i];

        // 如果满足条件则说明相交
        if (ua[i] >= 0 && ua[i] <= 1 && ub[i] >= 0 && ub[i] <= 1)
            return 1;
    }
    return 0;
}

/**
 * @brief 检测多个多边形与扩展后直线的碰撞
 * @author xzr 2025-01-13 
 * @param line 待检测的直线
 * @param poly 多个多边形集合，是三维矩阵，1:个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
 * @return TRUE(1) or FALSE(0)
*/
int chk_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp) 
{
    double per_vec[2];
    double left_line[2][2], right_line[2][2];
    double exp_copy = 0;

    // 计算直线垂直向量
    compute_perpendicular_vector(line, per_vec);

    for (size_t j = 0; j < (int)(exp / 0.5) + 1; j++)
    {
        // 计算扩展后的直线
        for (int i = 0; i < 2; i++)
        {
            left_line[i][0] = line[i][0] - per_vec[0] * exp_copy;
            left_line[i][1] = line[i][1] - per_vec[1] * exp_copy;

            right_line[i][0] = line[i][0] + per_vec[0] * exp_copy;
            right_line[i][1] = line[i][1] + per_vec[1] * exp_copy;
        }

        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++)
        {
            double(*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];

            printf("left_line:%d\n", chk_line_collision(left_line, crnt_poly, seg_count));
            printf("right_line:%d\n", chk_line_collision(right_line, crnt_poly, seg_count));

            if (chk_line_collision(left_line, crnt_poly, seg_count) || chk_line_collision(right_line, crnt_poly, seg_count))
            {
                return 1;
            }
        }
        exp_copy += 0.5;
    }
    return 0;
}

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
int chk_LR_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_left, double exp_right) 
{
    double per_vec[2];
    double left_line[2][2], right_line[2][2];
    double exp_l = 0, exp_r = 0;

    // 计算直线垂直向量
    compute_perpendicular_vector(line, per_vec);

    // 先检测左边
    for (size_t j = 0; j < (int)(exp_left / 0.5) + 1; j++)
    {
        // 计算扩展后的直线
        for (int i = 0; i < 2; i++)
        {
            left_line[i][0] = line[i][0] - per_vec[0] * exp_l;
            left_line[i][1] = line[i][1] - per_vec[1] * exp_l;
        }

        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++)
        {
            double(*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];

            printf("left_line:%d\n", chk_line_collision(left_line, crnt_poly, seg_count));

            if (chk_line_collision(left_line, crnt_poly, seg_count))
            {
                return 1;
            }
        }
        exp_l += 0.5;
    }

    // 检测右边
    for (size_t j = 0; j < (int)(exp_right / 0.5) + 1; j++)
    {
        // 计算扩展后的直线
        for (int i = 0; i < 2; i++)
        {
            right_line[i][0] = line[i][0] + per_vec[0] * exp_r;
            right_line[i][1] = line[i][1] + per_vec[1] * exp_r;
        }

        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++)
        {
            double(*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];

            printf("right_line:%d\n", chk_line_collision(right_line, crnt_poly, seg_count));

            if (chk_line_collision(right_line, crnt_poly, seg_count))
            {
                return 1;
            }
        }
        exp_r += 0.5;
    }
    return 0;
}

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
int judge_elong_dir(double line[2][2], double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_max)
{
    double per_vec[2];
    double left_line[2][2], right_line[2][2];
    double exp_l = 0, exp_r = 0;
    int collision_flag_l = 0;
    int collision_flag_r = 0;
    int elong_flag = 2;

    // 计算直线垂直向量
    compute_perpendicular_vector(line, per_vec);

    // 先检测左边
    for (size_t j = 0; j < (int)(exp_max / 0.5) + 1; j++)
    {
        // 计算扩展后的直线
        for (int i = 0; i < 2; i++)
        {
            left_line[i][0] = line[i][0] - per_vec[0] * exp_l;
            left_line[i][1] = line[i][1] - per_vec[1] * exp_l;
        }

        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++)
        {
            double (*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];

            printf("left_line:%d\n", chk_line_collision(left_line, crnt_poly, seg_count));

            if (chk_line_collision(left_line, crnt_poly, seg_count))
            {
                collision_flag_l = 1;
                break;
            }
        }
        if (collision_flag_l)
            break;
        exp_l += 0.5;
    }

    // 检测右边
    for (size_t j = 0; j < (int)(exp_max / 0.5) + 1; j++)
    {
        // 计算扩展后的直线
        for (int i = 0; i < 2; i++)
        {
            right_line[i][0] = line[i][0] + per_vec[0] * exp_r;
            right_line[i][1] = line[i][1] + per_vec[1] * exp_r;
        }

        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++)
        {
            double (*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];

            printf("right_line:%d\n", chk_line_collision(right_line, crnt_poly, seg_count));

            if (chk_line_collision(right_line, crnt_poly, seg_count))
            {
                collision_flag_r = 1;
                break;
            }
        }
        if (collision_flag_r)
            break;
        exp_r += 0.5;
    }

    // 比较两边扩展系数大小来决定向增长方向，如果最大扩展系数下都没有发生碰撞则向左增长
    elong_flag =  exp_l >= exp_r ? ELON_L : ELON_R;
    
    return elong_flag;
}