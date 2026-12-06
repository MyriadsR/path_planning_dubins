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

#include "geometry_internal.h"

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


typedef struct { double s, t; } Local;

static Local project(const double p[], const double origin[], Edge axis)
{
    double dx = p[0]-origin[0], dy = p[1]-origin[1];
    double sx = dx*axis.ux, sy = dy*axis.uy;
    double s = sx+sy;
    double smag = fabs(sx)+fabs(sy);
    if (fabs(s) <= 8*DBL_EPSILON*smag) s = 0;
    else if (axis.len > 0 && s > axis.len && s - axis.len <= 8*DBL_EPSILON*smag) s = axis.len;
    double a = dy*axis.ux, b = dx*axis.uy;
    double t = a-b;
    if (fabs(t) <= 8*DBL_EPSILON*(fabs(a)+fabs(b))) t = 0;
    return (Local){s,t};
}

/* Liang-Barsky entry/exit parameters for one slab. */
static int clip_slab(double a, double b, double low, double high, double *enter, double *leave)
{
    if (a < low && b < low) return 0;
    if (a > high && b > high) return 0;
    if (a < low) *enter = fmax(*enter,(low-a)/(b-a));
    if (a > high) *enter = fmax(*enter,(high-a)/(b-a));
    if (b < low) *leave = fmin(*leave,(low-a)/(b-a));
    if (b > high) *leave = fmin(*leave,(high-a)/(b-a));
    return *enter <= *leave;
}

static int crosses_ray(Local a, Local b)
{
    double det = a.s*b.t-b.s*a.t;
    return (a.t > 0) != (b.t > 0) && (b.t > a.t ? det > 0 : det < 0);
}

static int disk_hits_edge(const double p[], const double a[], const double b[], Edge e, double r)
{
    double dx = p[0]-a[0], dy = p[1]-a[1];
    double s = dx*e.ux + dy*e.uy;
    if (s > 0 && s < e.len) return fabs(dy*e.ux-dx*e.uy) <= r;
    if (s >= e.len) {
        dx = p[0]-b[0];
        dy = p[1]-b[1];
    }
    if (fabs(dx) > r || fabs(dy) > r) return 0;
    return hypot(dx,dy) <= r;
}

enum Query { RECTANGLE, CAPSULE, CLEARANCES };

/* Signed intercept at a cap strictly between the two endpoint abscissas.
   The determinant form recognizes a cap corner on an inclined edge without
   first rounding the intersection parameter. */
static double cap_intercept(Local a, Local b, double cap)
{
    double u = (b.s-cap)*a.t, v = (a.s-cap)*b.t;
    if (fabs(u-v) <= 8*DBL_EPSILON*(fabs(u)+fabs(v))) return 0;
    return (u-v)/(b.s-a.s);
}

/* Walk the strip once, keeping just the preceding projected vertex. */
static int polygon_clearances(double p[][2], int n, int closed, const double origin[],
    Edge axis, double tol, double *lc, double *rc)
{
    Local b = project(p[0],origin,axis);
    int inside = 0;
    for (int j = 1; j <= n; ++j) {
        Local a = b;
        b = project(p[j],origin,axis);
        if (closed) inside ^= crosses_ray(a,b);
        /* Clamp only points immediately outside a cap. Expanding the strip
           would bias the intercept on a steeply inclined edge. */
        double L = axis.len;
        Local end = b;
        if (a.s < 0 && a.s >= -16*DBL_EPSILON) a.s = 0;
        if (end.s < 0 && end.s >= -16*DBL_EPSILON) end.s = 0;
        if (a.s > L && a.s <= L+tol) a.s = L;
        if (end.s > L && end.s <= L+tol) end.s = L;
        if ((a.s < 0 && end.s < 0) || (a.s > L && end.s > L)) continue;
        double ta = a.t, tb = end.t;
        if (a.s < 0 || a.s > L) ta = cap_intercept(a,end,a.s < 0 ? 0 : L);
        if (end.s < 0 || end.s > L) tb = cap_intercept(a,end,end.s < 0 ? 0 : L);
        double low = fmin(ta,tb), high = fmax(ta,tb);
        if (low <= 0 && high >= 0) return 1;
        if (low > 0 && low < *lc) *lc = low;
        if (high < 0 && -high < *rc) *rc = -high;
    }
    return inside;
}

static int query_line(const ObstacleSet *set, double line[2][2], double left, double right,
    enum Query query, double *lc, double *rc)
{
    if (!valid_set(set) || !line || !(left >= 0 && right >= 0) || !isfinite(left+right) ||
        !isfinite(line[0][0]) || !isfinite(line[0][1]) ||
        !isfinite(line[1][0]) || !isfinite(line[1][1])) return 1;
    Edge axis = make_edge(line[0],line[1]);
    double L = axis.len;
    if (!isfinite(L)) return 1;
    double radius = L ? left : fmin(left,right);
    if (!L && query == CLEARANCES) radius = 0; /* A one-sided expansion at a point has zero radius. */
    double tol = 16*DBL_EPSILON*fmax(1,L ? L : radius);
    double front = L+tol, back = -16*DBL_EPSILON;
    double top = left+16*DBL_EPSILON*fmax(1,left);
    double bottom = -right-16*DBL_EPSILON*fmax(1,right);
    double disk_radius = radius+16*DBL_EPSILON*fmax(1,radius);
    Bounds world = {0};
    if (set->cache) {
        world = vertex_bounds(line,1);
        if (!L || query == CAPSULE) {
            pad_bounds(&world,radius);
        } else {
            double nx = -axis.uy, ny = axis.ux;
            world.xmin += fmin(left*nx,-right*nx);
            world.xmax += fmax(left*nx,-right*nx);
            world.ymin += fmin(left*ny,-right*ny);
            world.ymax += fmax(left*ny,-right*ny);
        }
        double wscale = fmax(fmax(fabs(world.xmin),fabs(world.xmax)),
                             fmax(fabs(world.ymin),fabs(world.ymax)));
        pad_bounds(&world,2*tol + 32*DBL_EPSILON*fmax(1,fmax(wscale,fmax(left,right))));
    }
    for (int i = 0; i < set->count; ++i) {
        int n = set->edges[i];
        if (n < 1 || n >= MAX_VERTICES) return 1;
        const ObstacleCache *c = set->cache ? &set->cache[i] : NULL;
        if (c && disjoint(world,c->bounds)) continue;
        double (*p)[2] = set->poly[i];
        int closed = c ? c->closed : is_closed(p,n);
        if (!L) {
            if (closed && chk_line_collision(line,p,n)) return 1;
            for (int j = 0; j < n; ++j) {
                Edge e = c ? c->edges[j] : make_edge(p[j],p[j+1]);
                if (disk_hits_edge(line[0],p[j],p[j+1],e,disk_radius)) return 1;
            }
            continue;
        }
        if (c && c->rectangle && line[0][0] >= c->bounds.xmin && line[0][0] <= c->bounds.xmax &&
            line[0][1] >= c->bounds.ymin && line[0][1] <= c->bounds.ymax) return 1;
        if (query == CLEARANCES) {
            if (polygon_clearances(p,n,closed,line[0],axis,tol,lc,rc)) return 1;
            continue;
        }
        Local v[MAX_VERTICES];
        Bounds local = {DBL_MAX,-DBL_MAX,DBL_MAX,-DBL_MAX};
        for (int j = 0; j <= n; ++j) {
            v[j] = project(p[j],line[0],axis);
            include_point(&local,v[j].s,v[j].t);
            if (v[j].s >= back && v[j].s <= front &&
                v[j].t >= bottom && v[j].t <= top) return 1;
        }
        double cap = query == CAPSULE ? disk_radius : 0;
        Bounds band = {back-cap,front+cap,bottom,top};
        if (disjoint(local,band)) continue;

        int inside = 0;
        for (int j = 0; j < n; ++j) {
            Local a = v[j], b = v[j+1];
            if (closed) inside ^= crosses_ray(a,b);
            double lo = 0, hi = 1;
            if (clip_slab(a.s,b.s,back,front,&lo,&hi) &&
                clip_slab(a.t,b.t,bottom,top,&lo,&hi)) return 1;
            if (query == CAPSULE) {
                Edge e = c ? c->edges[j] : make_edge(p[j],p[j+1]);
                if (disk_hits_edge(line[0],p[j],p[j+1],e,disk_radius) ||
                    disk_hits_edge(line[1],p[j],p[j+1],e,disk_radius)) return 1;
            }
        }
        if (inside) return 1;
    }
    return 0;
}

int obstacle_set_chk_line_exp(const ObstacleSet *set, double line[2][2], double left, double right)
{
    return query_line(set,line,left,right,RECTANGLE,NULL,NULL);
}

int chk_LR_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double left, double right)
{
    ObstacleSet view = {poly,edges,count,NULL};
    return obstacle_set_chk_line_exp(&view,line,left,right);
}

int chk_line_exp_collision(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double exp)
{
    return chk_LR_line_exp_collision(line,poly,count,edges,exp,exp);
}

int obstacle_set_chk_capsule(const ObstacleSet *set, double line[2][2], double radius)
{
    return query_line(set,line,radius,radius,CAPSULE,NULL,NULL);
}

int chk_line_capsule_collision(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double radius)
{
    ObstacleSet view = {poly,edges,count,NULL};
    return obstacle_set_chk_capsule(&view,line,radius);
}

void obstacle_set_side_clearances(const ObstacleSet *set, double line[2][2], double limit,
    double *left_clear, double *right_clear)
{
    if (!left_clear || !right_clear) return;
    *left_clear = *right_clear = limit;
    if (query_line(set,line,limit,limit,CLEARANCES,left_clear,right_clear))
        *left_clear = *right_clear = 0;
}

void chk_line_side_clearances(double line[2][2], double poly[][MAX_VERTICES][2], int count,
    int edges[], double limit, double *lc, double *rc)
{
    ObstacleSet view = {poly,edges,count,NULL};
    obstacle_set_side_clearances(&view,line,limit,lc,rc);
}

int obstacle_set_judge_elong_dir(const ObstacleSet *set, double line[2][2], double limit)
{
    double left, right;
    obstacle_set_side_clearances(set,line,limit,&left,&right);
    return left >= right ? ELON_L : ELON_R;
}

int judge_elong_dir(double line[2][2], double poly[][MAX_VERTICES][2],
    int count, int edges[], double limit)
{
    double left, right;
    chk_line_side_clearances(line,poly,count,edges,limit,&left,&right);
    return left >= right ? ELON_L : ELON_R;
}
