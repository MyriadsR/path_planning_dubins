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

static double sweep(Arc arc)
{
    if (arc.sweep_angle > 0) return arc.sweep_angle;
    double raw = arc.end_angle - arc.init_angle;
    return raw >= 2*M_PI ? raw : mod2pi(raw);
}

static int within_angle(Arc arc, double dx, double dy)
{
    if (dx == 0 && dy == 0) return 1;
    double delta = mod2pi(atan2(dy,dx) - arc.init_angle);
    return delta <= sweep(arc) + 1e-12 || delta >= 2*M_PI - 1e-12;
}

int chk_single_overlap(double line[2][2], Arc arc, double x, double y)
{
    double tol = 1e-12 + 16 * DBL_EPSILON * fmax(fabs(x), fabs(y));
    return x >= fmin(line[0][0],line[1][0]) - tol && x <= fmax(line[0][0],line[1][0]) + tol &&
           y >= fmin(line[0][1],line[1][1]) - tol && y <= fmax(line[0][1],line[1][1]) + tol &&
           within_angle(arc, x - arc.x, y - arc.y);
}

/* Project the center onto the edge's supporting line, including vertical edges. */
static int crosses_circle(double edge[2][2], Arc arc, double r)
{
    double ux = edge[1][0] - edge[0][0], uy = edge[1][1] - edge[0][1];
    double length = hypot(ux,uy);
    if (!length) return 0;
    ux /= length;
    uy /= length;
    double normal = (edge[0][0] - arc.x) * (-uy) + (edge[0][1] - arc.y) * ux;
    double delta = (r - fabs(normal)) * (r + fabs(normal));
    if (delta < -(1e-12 + 16 * DBL_EPSILON * r*r)) return 0;
    double along = sqrt(fmax(0, delta));
    double x = arc.x - normal * uy, y = arc.y + normal * ux;
    return chk_single_overlap(edge,arc,x+along*ux,y+along*uy) ||
           chk_single_overlap(edge,arc,x-along*ux,y-along*uy);
}

static int intersects_sector(Arc arc, double poly[][2], int n, double inner, double outer)
{
    /* Radial caps also detect a sector entirely contained by the polygon. */
    for (int i = 0; i < 2; ++i) {
        double angle = arc.init_angle + (i ? sweep(arc) : 0);
        double c = cos(angle), s = sin(angle);
        double cap[2][2] = {{arc.x+inner*c,arc.y+inner*s},{arc.x+outer*c,arc.y+outer*s}};
        if (chk_line_collision(cap, poly, n)) return 1;
    }
    for (int i = 0; i < n; ++i) {
        double x = poly[i][0] - arc.x, y = poly[i][1] - arc.y, r = hypot(x,y);
        if (r >= inner - 1e-12 && r <= outer + 1e-12 && within_angle(arc,x,y)) return 1;
        if (crosses_circle(&poly[i], arc, outer) ||
            (inner > 0 && inner < outer && crosses_circle(&poly[i], arc, inner))) return 1;
    }
    return 0;
}

int chk_arc_angle_overlap(double poly[][2], int n, Arc arc)
{
    return intersects_sector(arc,poly,n,arc.radius,arc.radius);
}

int chk_arc_poly_collision(Arc arc, double poly[][MAX_VERTICES][2], int count,
    int edges[], double exp_out, double exp_in)
{
    if (!(arc.radius >= 0 && exp_out >= 0 && exp_in >= 0 && arc.sweep_angle >= 0) ||
        !isfinite(arc.radius + exp_out + exp_in) || count < 0 || (count && (!edges || !poly))) return 1;
    for (int i = 0; i < count; ++i) {
        if (edges[i] < 1 || edges[i] >= MAX_VERTICES ||
            intersects_sector(arc,poly[i],edges[i],fmax(0,arc.radius-exp_in),arc.radius+exp_out)) return 1;
    }
    return 0;
}
