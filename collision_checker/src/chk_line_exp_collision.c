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

static int orientation(const double a[2], const double b[2], const double p[2])
{
    double u = (b[0] - a[0]) * (p[1] - a[1]);
    double v = (b[1] - a[1]) * (p[0] - a[0]);
    double tol = 16 * DBL_EPSILON * (fabs(u) + fabs(v));
    return (u - v > tol) - (v - u > tol);
}

static int between(double x, double a, double b)
{
    double tol = 16 * DBL_EPSILON * fmax(1, fmax(fabs(a), fabs(b)));
    return x >= fmin(a,b) - tol && x <= fmax(a,b) + tol;
}

static int in_box(const double a[2], const double b[2], const double p[2])
{
    return between(p[0], a[0], b[0]) && between(p[1], a[1], b[1]);
}

static int intersects(const double a[2], const double b[2], const double c[2], const double d[2])
{
    int ac = orientation(a,b,c), ad = orientation(a,b,d);
    int ca = orientation(c,d,a), cb = orientation(c,d,b);
    return (ac * ad < 0 && ca * cb < 0) ||
        (!ac && in_box(a,b,c)) || (!ad && in_box(a,b,d)) ||
        (!ca && in_box(c,d,a)) || (!cb && in_box(c,d,b));
}

int chk_line_collision(double line[2][2], double poly[][2], int n)
{
    if (!poly || !line || n < 1) return 1;
    int inside = 0;
    for (int i = 0; i < n; ++i) {
        const double *a = poly[i], *b = poly[i+1], *p = line[0];
        if (intersects(line[0], line[1], a, b)) return 1;
        if ((a[1] > p[1]) != (b[1] > p[1]) &&
            orientation(a,b,p) == (b[1] > a[1] ? 1 : -1)) inside ^= 1;
    }
    return n >= 3 && inside && poly[0][0] == poly[n][0] && poly[0][1] == poly[n][1];
}

int chk_LR_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double left, double right)
{
    if (!line || count < 0 || (count && (!poly || !edges)) ||
        !(left >= 0 && right >= 0) || !isfinite(left + right)) return 1;
    double dx = line[1][0] - line[0][0], dy = line[1][1] - line[0][1];
    double length = hypot(dx,dy);
    double nx = length ? -dy / length : 0, ny = length ? dx / length : 0;
    double box[5][2];
    for (int i = 0; i < 4; ++i) {
        int endpoint = i == 1 || i == 2;
        double offset = i < 2 ? left : -right;
        box[i][0] = line[endpoint][0] + offset * nx;
        box[i][1] = line[endpoint][1] + offset * ny;
    }
    memcpy(box[4], box[0], sizeof(box[0]));
    for (int i = 0; i < count; ++i) {
        if (edges[i] < 1 || edges[i] >= MAX_VERTICES) return 1;
        if (!(left + right) || !length) {
            if (chk_line_collision(line, poly[i], edges[i])) return 1;
        } else {
            for (int j = 0; j < 4; ++j)
                if (chk_line_collision(&box[j], poly[i], edges[i])) return 1;
            if (chk_line_collision(poly[i], box, 4)) return 1;
        }
    }
    return 0;
}

int chk_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double exp)
{
    return chk_LR_line_exp_collision(line, poly, count, edges, exp, exp);
}

static double clearance(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double limit, int side)
{
    double low = 0, high = limit;
    for (int i = 0; i <= 42; ++i) {
        double mid = i ? (low + high) / 2 : high;
        if (chk_LR_line_exp_collision(line, poly, count, edges,
                side == ELON_L ? mid : 0, side == ELON_R ? mid : 0)) high = mid;
        else if (!i) return limit;
        else low = mid;
    }
    return low;
}

int judge_elong_dir(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double limit)
{
    return clearance(line,poly,count,edges,limit,ELON_L) >=
           clearance(line,poly,count,edges,limit,ELON_R) ? ELON_L : ELON_R;
}
