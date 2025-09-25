/**
* *********************************************************
*
* @file: chk_cross_collision.c
* @brief: 检测生成的dubins路径交叉点是否符合安全距离
* @author: xzr
* @date: 2025-02-26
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
 * @brief 找出相同时间内不符合安全半径的交叉点
 * @author xzr 2025-02-26 
 * @param points1 路径点1
 * @param points2 路径点2
 * @param num 总路径点数
 * @param r 安全半径
*/
void chk_safe_cross(double points1[][3], double points2[][3], int num, double r)
{
    FILE *file;
    file = fopen("../bin/cross_point.txt", "a"); // 打开文件用于写内容

    double dist = DBL_MAX;
    int flag = 0;
    for (size_t i = 0; i < num; i++)
    {
        dist = hypot(points1[i][0] - points2[i][0], points1[i][1] - points2[i][1]);
        if (dist <= r)
        {
            fprintf(file, "%f %f %f  %f %f %f\n", points1[i][0], points1[i][1], points1[i][2], points2[i][0], points2[i][1], points2[i][2]); // 写入文件
            flag++;
        }
    }
    if (flag > 0)
    {
        printf("There are %d cross points!\n", flag);
    }
    else
    {
        printf("There is no cross point!\n");
    }
    fclose(file);
}

