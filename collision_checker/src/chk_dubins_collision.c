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
int chk_dubins_collision(const int mode[3], const double length[3], const double max_curv, const double init_pose[3], 
                            double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_l, double exp_r)
{
    double r = 1 / max_curv;
    double start[3] = {init_pose[0], init_pose[1], init_pose[2]};
    int collision_flag = 0;

    // 三种类型依次判断
    for (size_t i = 0; i < 3; i++)
    {
        printf("The %d segment.\n", i);
        if (mode[i] == DUBINS_NONE)
        {
            printf("wrong mode!\n");
            return 1;
        }
        else if (mode[i] == DUBINS_L)
        {
            double new_pose[3];
            NewPoseGet(mode[i], length[i], max_curv, start, new_pose);

            Arc arc_left;
            arc_left.x = start[0] - r * sin(start[2]);
            arc_left.y = start[1] + r * cos(start[2]);
            arc_left.init_angle = mod2pi(atan2(start[1] - arc_left.y, start[0] - arc_left.x));
            arc_left.end_angle = mod2pi(atan2(new_pose[1] - arc_left.y, new_pose[0] - arc_left.x));
            arc_left.radius = r;
            if (chk_arc_poly_collision(arc_left, poly, shape_count, seg_counts, exp_l, exp_r))
                collision_flag++;
            start[0] = new_pose[0];
            start[1] = new_pose[1];
            start[2] = new_pose[2];
        }
        else if (mode[i] == DUBINS_R)
        {
            double new_pose[3];
            NewPoseGet(mode[i], length[i], max_curv, start, new_pose);

            Arc arc_right;
            arc_right.x = start[0] + r * sin(start[2]);
            arc_right.y = start[1] - r * cos(start[2]);
            arc_right.init_angle = mod2pi(atan2(new_pose[1] - arc_right.y, new_pose[0] - arc_right.x));
            arc_right.end_angle = mod2pi(atan2(start[1] - arc_right.y, start[0] - arc_right.x));
            arc_right.radius = r;
            if (chk_arc_poly_collision(arc_right, poly, shape_count, seg_counts, exp_l, exp_r))
                collision_flag++;
            start[0] = new_pose[0];
            start[1] = new_pose[1];
            start[2] = new_pose[2];
        }
        else if (mode[i] == DUBINS_S)
        {
            double new_pose[3];
            double line[2][2];
            NewPoseGet(mode[i], length[i], max_curv, start, new_pose);
            line[0][0] = start[0];
            line[0][1] = start[1];
            line[1][0] = new_pose[0];
            line[1][1] = new_pose[1];
            if (chk_LR_line_exp_collision(line, poly, shape_count, seg_counts, exp_l, exp_r))
                collision_flag++;
            start[0] = new_pose[0];
            start[1] = new_pose[1];
            start[2] = new_pose[2];
        }
    }
    if (collision_flag == 0)
    {
        return 0;
    }
    else
    {
        return 1;
    }
}