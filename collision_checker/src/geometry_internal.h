#ifndef GEOMETRY_INTERNAL_H
#define GEOMETRY_INTERNAL_H
#include <chk_collision.h>

typedef struct { double xmin, xmax, ymin, ymax; } Bounds;
typedef struct { double ux, uy, len; } Edge;
typedef struct ObstacleCache {
    Bounds bounds;
    int closed, rectangle;
    Edge edges[MAX_VERTICES-1];
} ObstacleCache;

static inline Bounds point_bounds(double x, double y)
{
    return (Bounds){x,x,y,y};
}

static inline void include_point(Bounds *b, double x, double y)
{
    if (x < b->xmin) b->xmin = x;
    if (x > b->xmax) b->xmax = x;
    if (y < b->ymin) b->ymin = y;
    if (y > b->ymax) b->ymax = y;
}

static inline Bounds vertex_bounds(double p[][2], int n)
{
    Bounds b = point_bounds(p[0][0],p[0][1]);
    for (int i = 1; i <= n; ++i) include_point(&b,p[i][0],p[i][1]);
    return b;
}

static inline void pad_bounds(Bounds *b, double d)
{
    b->xmin -= d;
    b->xmax += d;
    b->ymin -= d;
    b->ymax += d;
}

static inline int disjoint(Bounds a, Bounds b)
{
    return a.xmax < b.xmin || a.xmin > b.xmax || a.ymax < b.ymin || a.ymin > b.ymax;
}

static inline int is_closed(double p[][2], int n)
{
    return n >= 3 && p[0][0] == p[n][0] && p[0][1] == p[n][1];
}

static inline Edge make_edge(const double a[], const double b[])
{
    double dx = b[0]-a[0], dy = b[1]-a[1], len = hypot(dx,dy);
    return len ? (Edge){dx/len,dy/len,len} : (Edge){0,0,0};
}

static inline int valid_set(const ObstacleSet *set)
{
    return set && set->count >= 0 && (!set->count || (set->poly && set->edges));
}

#endif
