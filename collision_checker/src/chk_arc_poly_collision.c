/**
* *********************************************************
*
* @file: chk_arc_poly_collision.c
* @brief: 检测线段与圆弧的碰撞
* @author: xzr
* @date: 2025-01-26
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/
#include <chk_collision.h>
#include <math_help.h>


/**
 * @brief 检测线段与圆弧交点是否在圆弧上
 * @author xzr 2025-01-27 
 * @param line 线段坐标
 * @param arc 待检测圆弧
 * @param x 交点x坐标
 * @param y 交点y坐标
 * @return TRUE(1) or FALSE(0)
*/
int chk_single_overlap(double line[2][2], Arc arc, double x, double y)
{
    double a = arc.x;
    double b = arc.y;
    double init_ang = arc.init_angle;
    double end_ang = arc.end_angle;
    double x1 = line[0][0], y1 = line[0][1], x2 = line[1][0], y2 = line[1][1];
    double y_max = (y1 > y2) ? y1 : y2; 
    double y_min = (y1 < y2) ? y1 : y2; 
    
    // 判断交点是否在线段上
    if ((x1 <= x) && (x <= x2) && (y_min <= y) && (y <= y_max))     // y1不一定小于y2
    {
        // 交点在线段上，判断是否在圆弧上
        double theta = atan2(y - b, x - a);
        // 将theta限制在[0, 2pi)之间
        theta = mod2pi(theta);

        // 起始角度等于终止角度，不是圆，变成一个点，则不会相交
        if (fabs(init_ang - end_ang) < 1e-10)
        {
            return 0;
        }
        
        // 分两种情况，圆弧没有越过2pi和越过2pi
        if (init_ang < end_ang)
        {
            return (init_ang <= theta) && (theta <= end_ang);
        }
        else
        {
            return !((end_ang <= theta) && (theta <= init_ang));
        }
    }
    return 0;
}


/**
 * @brief 检验单个多边形与圆弧的交点是否在圆弧上
 * @author xzr 2025-01-26 
 * @ref https://blog.csdn.net/weixin_51545953/article/details/130419439
 * @param crnt_poly 多边形顶点集合
 * @param seg_count 多边形边数
 * @param arc 待检测圆弧，注意圆弧角度都为逆时针旋转
 * @return TRUE(1) or FALSE(0)
*/
int chk_arc_angle_overlap(double crnt_poly[][2], int seg_count, Arc arc)
{
    for (size_t i = 0; i < seg_count; i++)
    {
        double x1 = crnt_poly[i][0], y1 = crnt_poly[i][1];
        double x2 = crnt_poly[i+1][0], y2 = crnt_poly[i+1][1];

        double a = arc.x;
        double b = arc.y;
        double r = arc.radius;
        double init_ang = arc.init_angle;
        double end_ang = arc.end_angle;

        // 保证 x1 <= x2
        if (x1 > x2)
        {
            swap(&x1, &x2);
            swap(&y1, &y2);
        }
        double line[2][2] = {{x1, y1}, {x2, y2}};

        // 开始判断
        if (fabs(x1 - x2) < 1e-12)
        {
            // 特殊情况，x1 = x2
            double c = x1;
            double temp = r * r - (c - a) * (c - a);
            if (temp >= 1e-12)
            {
                // 判断直线和圆的两个交点是否在线段上，如果不在，说明线段和圆弧必然不相交，否则进行下一步判断
                // 计算两个交点坐标(x11, y11)和(x22, y22)
                double x11 = c, x22 = c;
                double y11 = b + sqrt(temp);
                double y22 = b - sqrt(temp);

                // 判断两个交点是否相等
                if (fabs(y11 - y22) < 1e-12)
                {
                    // 两个交点相等则只需判断其中一个点
                    if (chk_single_overlap(line, arc, x11, y11)) 
                        return 1;
                }
                else
                {
                    if (chk_single_overlap(line, arc, x11, y11) || chk_single_overlap(line, arc, x22, y22)) // 两个交点不相等，则分别进行判断             
                        return 1;
                }
            }
        }
        else
        {
            // 第一步（粗略判断）：将线段当成直线，将圆弧当成圆，如果直线和圆不相交，则线段和圆弧必然不相交，否则进行下一步判断
            // 1.1 根据公式，计算直线方程 y=kx+c 中的 k 和 c
            double k = (y1 - y2) / (x1 - x2);
            double c = y1 - k * x1;
            // 1.2 根据韦达定理判断式（6）是否存在实数根
            double d = c - b;
            double varDelta = pow(2 * k * d - 2 * a, 2) - 4 * (1 + k * k) * (a * a + d * d - r * r);
            if (varDelta >= -1e-12)
            {
                // 第二步：判断直线和圆的两个交点是否在线段上，如果不在，说明线段和圆弧必然不相交，否则进行下一步判断
                // 计算两个交点坐标(x11, y11)和(x22, y22)
                double x11 = (2 * a - 2 * k * d + sqrt(varDelta)) / (2 * (1 + k * k));
                double x22 = (2 * a - 2 * k * d - sqrt(varDelta)) / (2 * (1 + k * k));
                double y11 = k * x11 + c;
                double y22 = k * x22 + c;
                // 判断两个交点是否相等
                if (varDelta < 1e-12)
                {
                    // 两个交点相等则只需判断其中一个点
                    if (chk_single_overlap(line, arc, x11, y11))
                        return 1;
                }
                else
                {
                    // 两个交点不相等，则分别进行判断
                    if (chk_single_overlap(line, arc, x11, y11) || chk_single_overlap(line, arc, x22, y22))
                        return 1;
                }
            }
        }
    }
    return 0;
}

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
int chk_arc_poly_collision(Arc arc, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp_out, double exp_in)
{
    Arc arc_inner = arc, arc_out = arc;
    
    // 计算圆弧中点
    double mid_angle;
    if (arc.init_angle < arc.end_angle)
    {
        mid_angle = (arc.init_angle + arc.end_angle) / 2;
    }
    else
    {
        mid_angle = (arc.init_angle + arc.end_angle) / 2 + M_PI;
    }
    double mid_point_x = arc.x + arc.radius * cos(mid_angle);
    double mid_point_y = arc.y + arc.radius * sin(mid_angle);

    // 计算平移后的圆心坐标
    double vec[1][2];       // 圆心指向圆弧中点的向量
    vec[0][0] = mid_point_x - arc.x;
    vec[0][1] = mid_point_y - arc.y;
    double magnitude = hypot(vec[0][0], vec[0][1]); // 归一化
    vec[0][0] /= magnitude;
    vec[0][1] /= magnitude;

    double exp_copy_in = 0;
    double exp_copy_out = 0;

    // 内圆检测
    for (size_t j = 0; j < (int)(exp_in / 0.5) + 1; j++)
    {
        double inner_point_x, inner_point_y;
        inner_point_x = arc.x - vec[0][0] * exp_copy_in;
        inner_point_y = arc.y - vec[0][1] * exp_copy_in;
        
        // 重新赋予内圆圆心坐标
        arc_inner.x = inner_point_x;
        arc_inner.y = inner_point_y;
    
        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++) 
        {
            double (*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];
            
            printf("arc_inner:%d\n", chk_arc_angle_overlap(crnt_poly, seg_count, arc_inner));
            if (chk_arc_angle_overlap(crnt_poly, seg_count, arc_inner)) 
            {
                return 1;
            }
        }
        exp_copy_in += 0.5;
    }

    // 外圆检测
    for (size_t j = 0; j < (int)(exp_out / 0.5) + 1; j++)
    {
        double out_point_x, out_point_y;
        out_point_x = arc.x + vec[0][0] * exp_copy_out;
        out_point_y = arc.y + vec[0][1] * exp_copy_out;
        
        // 重新赋予外圆圆心坐标
        arc_out.x = out_point_x;
        arc_out.y = out_point_y;
    
        // 对每个多边形进行碰撞检测
        for (int i = 0; i < shape_count; i++) 
        {
            double (*crnt_poly)[2] = poly[i];
            int seg_count = seg_counts[i];
            
            printf("arc_out:%d\n", chk_arc_angle_overlap(crnt_poly, seg_count, arc_out));
            if (chk_arc_angle_overlap(crnt_poly, seg_count, arc_out)) 
            {
                return 1;
            }
        }
        exp_copy_out += 0.5;
    }
    return 0;
}