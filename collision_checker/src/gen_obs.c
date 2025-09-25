/**
* *********************************************************
*
* @file: gen_obs.c
* @brief: 生成障碍物
* @author: xzr
* @date: 2025-03-01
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
 * @brief 在指定位置生成一个指定长宽的矩形障碍物
 * @author xzr 2025-03-01 
 * @param obs 障碍物矩阵
 * @param length 矩形长度
 * @param width 矩形宽度
 * @param centre 矩形中心
*/
void gen_rec_obs(double obs[][2], double length, double width, double centre[2])
{
    obs[0][0] = centre[0] - length / 2;
    obs[0][1] = centre[1] - width / 2;
    obs[1][0] = centre[0] + length / 2;
    obs[1][1] = centre[1] - width / 2;
    obs[2][0] = centre[0] + length / 2;
    obs[2][1] = centre[1] + width / 2;
    obs[3][0] = centre[0] - length / 2;
    obs[3][1] = centre[1] + width / 2;
    obs[4][0] = centre[0] - length / 2;
    obs[4][1] = centre[1] - width / 2;
}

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
void rand_gen_rec_obs(double obs[][MAX_VERTICES][2], int num, double dist, int rang_length[], int rang_width[], 
                        int length[], int width[], double start[2], double goal[2])
{
    // 随机生成矩形中心
    double centre[num][2], rec_length[num], rec_width[num];
    int count = 0;
    int i = 0;
    while (i < num)
    {
        centre[i][0] = (double)(rand() % (rang_length[1] - rang_length[0] + 1) + rang_length[0]);
        centre[i][1] = (double)(rand() % (rang_width[1] - rang_width[0] + 1) + rang_width[0]);
        rec_length[i] = (double)(rand() % (length[1] - length[0] + 1) + length[0]);
        rec_width[i] = (double)(rand() % (width[1] - width[0] + 1) + width[0]);

        // 检测顶点是否都在指定范围内
        gen_rec_obs(obs[i], rec_length[i], rec_width[i], centre[i]);
        double rang_flag = 0;
        for (size_t j = 0; j < 4; j++)
        {
            if (obs[i][j][0] < rang_length[0] || obs[i][j][0] > rang_length[1] ||
                obs[i][j][1] < rang_width[0] || obs[i][j][1] > rang_width[1])
            {
                rang_flag = 1;
                break;
            }
        }
        // 如果超出范围则重新生成
        if (rang_flag == 1)
            continue;

        // 检测起始点和目标点是否包含进障碍物
        double contain_flag = 0;
        if (obs[i][0][0] <= start[0] && start[0] <= obs[i][0][0] + rec_length[i] &&
            obs[i][0][1] <= start[1] && start[1] <= obs[i][0][1] + rec_width[i])
        {
            contain_flag = 1;
            break;
        }
        else if (obs[i][0][0] <= goal[0] && goal[0] <= obs[i][0][0] + rec_length[i] &&
                 obs[i][0][1] <= goal[1] && goal[1] <= obs[i][0][1] + rec_width[i])
        {
            contain_flag = 1;
            break;
        }
        // 如果包含则重新生成
        if (contain_flag == 1)
            continue;

        // 检测当前生成的障碍物与之前的障碍物距离是否足够
        double dist_flag = 0;
        for (size_t j = 0; j < count; j++)
        {   
            if (hypot(centre[i][0] - centre[j][0], centre[i][1]- centre[j][1]) < dist)
            {
                dist_flag = 1;
                break;
            }
        }

        // 如果距离不够则重新生成
        if (dist_flag == 1)
            continue;

        count++;
        i++;
    }
}
