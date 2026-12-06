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

#include "geometry_internal.h"

typedef struct {
    Arc arc;
    double sweep, inner, outer, inner2, outer2, tol;
    double caps[2][2][2];
    Bounds bounds;
} Sector;

static double sweep(Arc arc)
{
    if (arc.sweep_angle > 0) return arc.sweep_angle;
    double raw = arc.end_angle - arc.init_angle;
    return raw >= 2*M_PI ? raw : mod2pi(raw);
}

static int covers_angle(double start, double span, double angle)
{
    if (span >= 2*M_PI) return 1;
    double delta = mod2pi(angle-start);
    return delta <= span + 1e-12 || delta >= 2*M_PI-1e-12;
}

static int covers_vector(Arc arc, double span, double dx, double dy)
{
    return span >= 2*M_PI || (!dx && !dy) || covers_angle(arc.init_angle,span,atan2(dy,dx));
}

int chk_single_overlap(double line[2][2], Arc arc, double x, double y)
{
    double tol = 1e-12 + 16*DBL_EPSILON*fmax(fabs(x),fabs(y));
    return x >= fmin(line[0][0],line[1][0])-tol && x <= fmax(line[0][0],line[1][0])+tol &&
           y >= fmin(line[0][1],line[1][1])-tol && y <= fmax(line[0][1],line[1][1])+tol &&
           covers_vector(arc,sweep(arc),x-arc.x,y-arc.y);
}

static Sector make_sector(Arc arc, double inner, double outer)
{
    Sector s = {.arc=arc,.sweep=sweep(arc),.inner=inner,.outer=outer};
    s.tol = 1e-12 + 16*DBL_EPSILON*outer;
    double low = fmax(0,inner-s.tol), high = outer+s.tol;
    s.inner2 = low*low;
    s.outer2 = high*high;
    s.bounds = (Bounds){DBL_MAX,-DBL_MAX,DBL_MAX,-DBL_MAX};
    for (int i = 0; i < 2; ++i) {
        double angle = arc.init_angle + (i ? s.sweep : 0);
        double c = cos(angle), sn = sin(angle);
        for (int j = 0; j < 2; ++j) {
            double r = j ? outer : inner;
            s.caps[i][j][0] = arc.x+r*c;
            s.caps[i][j][1] = arc.y+r*sn;
            include_point(&s.bounds,s.caps[i][j][0],s.caps[i][j][1]);
        }
    }
    static const int axes[4][2] = {{1,0},{0,1},{-1,0},{0,-1}};
    for (int i = 0; i < 4; ++i)
        if (covers_angle(arc.init_angle,s.sweep,i*(M_PI/2)))
            include_point(&s.bounds,arc.x+outer*axes[i][0],arc.y+outer*axes[i][1]);
    pad_bounds(&s.bounds,s.tol+outer*1e-12+16*DBL_EPSILON*fmax(fabs(arc.x),fabs(arc.y)));
    return s;
}

/* Both circles share the same foot on the supporting line. The roots are
   distances along the unit edge, so endpoint tests require no division. */
static int circle_roots(const Sector *s, Edge e, double along, double normal, double r)
{
    if (fabs(normal) > r+s->tol) return 0;
    double offset = sqrt(fmax(0,(r-fabs(normal))*(r+fabs(normal))));
    for (int sign = -1; sign <= 1; sign += 2) {
        double h = sign*offset, pos = along+h;
        if (pos >= -s->tol && pos <= e.len+s->tol &&
            covers_vector(s->arc,s->sweep,h*e.ux-normal*e.uy,h*e.uy+normal*e.ux)) return 1;
    }
    return 0;
}

static int intersects_sector(Sector *s, double p[][2], int n, const ObstacleCache *c)
{
    Bounds b = c ? c->bounds : vertex_bounds(p,n);
    if (disjoint(s->bounds,b)) return 0;
    double x = p[0][0]-s->arc.x, y = p[0][1]-s->arc.y, r2 = x*x+y*y;
    for (int j = 0; ; ++j) {
        if (r2 >= s->inner2 && r2 <= s->outer2 && covers_vector(s->arc,s->sweep,x,y)) return 1;
        if (j == n) break;
        double bx = p[j+1][0]-s->arc.x, by = p[j+1][1]-s->arc.y, b2 = bx*bx+by*by;
        if (fmax(r2,b2) >= s->inner2) {
            Edge e = c ? c->edges[j] : make_edge(p[j],p[j+1]);
            double along = -(x*e.ux+y*e.uy), normal = y*e.ux-x*e.uy;
            double nearest = along <= 0 ? r2 : along >= e.len ? b2 : normal*normal;
            if (e.len && nearest <= s->outer2 &&
                (circle_roots(s,e,along,normal,s->outer) ||
                 (s->inner > 0 && s->inner < s->outer && circle_roots(s,e,along,normal,s->inner)))) return 1;
        }
        x = bx;
        y = by;
        r2 = b2;
    }
    /* The first cap doubles as a witness for complete polygon containment. */
    return chk_line_collision(s->caps[0],p,n) ||
           (s->sweep > 0 && s->sweep < 2*M_PI && chk_line_collision(s->caps[1],p,n));
}

int chk_arc_angle_overlap(double poly[][2], int n, Arc arc)
{
    if (!poly || n < 1 || !(arc.radius >= 0 && arc.sweep_angle >= 0) ||
        !isfinite(arc.radius) || !isfinite(arc.x) || !isfinite(arc.y) ||
        !isfinite(arc.init_angle) || !isfinite(arc.end_angle) || !isfinite(arc.sweep_angle)) return 1;
    Sector s = make_sector(arc,arc.radius,arc.radius);
    return intersects_sector(&s,poly,n,NULL);
}

int obstacle_set_chk_arc(const ObstacleSet *set, Arc arc, double exp_out, double exp_in)
{
    if (!valid_set(set) || !(arc.radius >= 0 && exp_out >= 0 && exp_in >= 0 && arc.sweep_angle >= 0) ||
        !isfinite(arc.radius+exp_out+exp_in) || !isfinite(arc.x) || !isfinite(arc.y) ||
        !isfinite(arc.init_angle) || !isfinite(arc.end_angle) || !isfinite(arc.sweep_angle)) return 1;
    Sector s = make_sector(arc,fmax(0,arc.radius-exp_in),arc.radius+exp_out);
    for (int i = 0; i < set->count; ++i) {
        int n = set->edges[i];
        if (n < 1 || n >= MAX_VERTICES ||
            intersects_sector(&s,set->poly[i],n,set->cache ? &set->cache[i] : NULL)) return 1;
    }
    return 0;
}

int chk_arc_poly_collision(Arc arc, double poly[][MAX_VERTICES][2], int count,
    int edges[], double exp_out, double exp_in)
{
    ObstacleSet view = {poly,edges,count,NULL};
    return obstacle_set_chk_arc(&view,arc,exp_out,exp_in);
}
