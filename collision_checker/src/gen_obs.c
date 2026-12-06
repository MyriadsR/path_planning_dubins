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
static double sample_range(const int range[])
{
    return range[0] + ((double)range[1] - range[0]) * rand() / RAND_MAX;
}

int rand_gen_rec_obs_multi(double obs[][MAX_VERTICES][2], int num, double dist,
    const int xr[], const int yr[], const int lengths[], const int widths[],
    const double avoid[][2], int avoid_count)
{
    if (!obs || num < 0 || !xr || !yr || !lengths || !widths || avoid_count < 0 ||
        (avoid_count && !avoid) || !(dist >= 0) || xr[0] > xr[1] || yr[0] > yr[1] ||
        lengths[0] <= 0 || lengths[0] > lengths[1] || widths[0] <= 0 || widths[0] > widths[1])
        return -1;
    int count = 0;
    for (long long tries = 0; count < num && tries < 2000LL * num; ++tries) {
        double center[2] = {sample_range(xr),sample_range(yr)};
        double candidate[5][2];
        gen_rec_obs(candidate,sample_range(lengths),sample_range(widths),center);
        if (candidate[0][0] < xr[0] || candidate[2][0] > xr[1] ||
            candidate[0][1] < yr[0] || candidate[2][1] > yr[1]) continue;
        int reject = 0;
        for (int j = 0; j < avoid_count && !reject; ++j)
            reject = avoid[j][0] >= candidate[0][0] && avoid[j][0] <= candidate[2][0] &&
                     avoid[j][1] >= candidate[0][1] && avoid[j][1] <= candidate[2][1];
        for (int j = 0; j < count && !reject; ++j)
            reject = hypot(center[0] - (obs[j][0][0]+obs[j][2][0])/2,
                           center[1] - (obs[j][0][1]+obs[j][2][1])/2) < dist;
        if (reject) continue;
        memcpy(obs[count++], candidate, sizeof(candidate));
    }
    return count;
}

int rand_gen_rec_obs(double obs[][MAX_VERTICES][2], int num, double dist, int xr[], int yr[],
    int lengths[], int widths[], double start[2], double goal[2])
{
    if (!start || !goal) return -1;
    double avoid[2][2] = {{start[0],start[1]},{goal[0],goal[1]}};
    return rand_gen_rec_obs_multi(obs,num,dist,xr,yr,lengths,widths,avoid,2);
}
