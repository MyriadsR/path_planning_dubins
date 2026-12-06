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
int chk_safe_cross_to(double a[][3], double b[][3], int n, double r, const char *filename)
{
    if (n < 0 || !(r >= 0) || (n && (!a || !b))) return -1;
    FILE *out = filename ? fopen(filename,"a") : NULL;
    if (filename && !out) return -1;
    int count = 0;
    for (int i = 0; i < n; ++i) {
        if (hypot(a[i][0]-b[i][0], a[i][1]-b[i][1]) <= r) {
            ++count;
            if (out && fprintf(out,"%.17g %.17g %.17g  %.17g %.17g %.17g\n",
                a[i][0],a[i][1],a[i][2],b[i][0],b[i][1],b[i][2]) < 0) {
                count = -1;
                break;
            }
        }
    }
    if (out && fclose(out)) return -1;
    return count;
}

int chk_safe_cross(double a[][3], double b[][3], int n, double r)
{
    return chk_safe_cross_to(a,b,n,r,NULL);
}
