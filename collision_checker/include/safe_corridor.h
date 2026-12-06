#ifndef SAFE_CORRIDOR_H
#define SAFE_CORRIDOR_H

#include <chk_collision.h>

#define SFC_MAX_PLANES 48

typedef struct {
    double a[SFC_MAX_PLANES][2], b[SFC_MAX_PLANES];
    int plane_count;
    double verts[SFC_MAX_PLANES][2];
    int vert_count;
    double center[2], inscribed_r, area;
} SafePolytope;

/* Zero-initialize before first use. A cell owns all original seed segments
   from the previous end index (or zero) through end_waypoint[i]. */
typedef struct {
    SafePolytope *polytopes;
    int count, capacity;
    int *end_waypoint;
    double xa, xb, ya, yb;
} SafeCorridor;

int sfc_inflate_segment(const ObstacleSet *set, const double p0[2], const double p1[2],
    double xa, double xb, double ya, double yb, double inflation, SafePolytope *out);
double sfc_polytope_margin(const SafePolytope *poly, const double p[2]);
int sfc_polytope_contains(const SafePolytope *poly, const double p[2], double margin);
int sfc_polytope_intersect(const SafePolytope *a, const SafePolytope *b,
    double xa, double xb, double ya, double yb, SafePolytope *out);
int sfc_build_corridor(const ObstacleSet *set, const double waypoints[][2], int n,
    double xa, double xb, double ya, double yb, double inflation, SafeCorridor *corridor);
void sfc_free_corridor(SafeCorridor *corridor);
int sfc_optimize_waypoints(const SafeCorridor *corridor, const ObstacleSet *set,
    double waypoints[][2], int n, double left, double right, double min_wall_margin, double angle_limit);

#endif

