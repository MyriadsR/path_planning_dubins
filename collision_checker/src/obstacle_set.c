#include "geometry_internal.h"

int obstacle_set_init(ObstacleSet *set, double poly[][MAX_VERTICES][2], int count, int edges[])
{
    if (!set) return 0;
    *set = (ObstacleSet){poly,edges,count,NULL};
    if (!valid_set(set)) goto fail;
    if (!count) return 1;
    set->cache = calloc((size_t)count,sizeof(*set->cache));
    if (!set->cache) goto fail;
    for (int i = 0; i < count; ++i) {
        int n = edges[i];
        if (n < 1 || n >= MAX_VERTICES) goto fail;
        ObstacleCache *c = &set->cache[i];
        double (*p)[2] = poly[i];
        c->bounds = vertex_bounds(p,n);
        c->closed = is_closed(p,n);
        c->rectangle = c->closed && n == 4 && c->bounds.xmin < c->bounds.xmax &&
                       c->bounds.ymin < c->bounds.ymax;
        for (int j = 0; j < n; ++j) {
            if (!isfinite(p[j][0]) || !isfinite(p[j][1]) ||
                !isfinite(p[j+1][0]) || !isfinite(p[j+1][1])) goto fail;
            c->edges[j] = make_edge(p[j],p[j+1]);
            if (c->rectangle) {
                int k = (j+2)%4;
                int horizontal = p[j][1] == p[j+1][1] && p[j][0] != p[j+1][0];
                int vertical = p[j][0] == p[j+1][0] && p[j][1] != p[j+1][1];
                c->rectangle = (horizontal && p[j+1][0] == p[k][0]) ||
                               (vertical && p[j+1][1] == p[k][1]);
            }
        }
    }
    return 1;
fail:
    obstacle_set_free(set);
    return 0;
}

void obstacle_set_free(ObstacleSet *set)
{
    if (set) {
        free(set->cache);
        *set = (ObstacleSet){NULL,NULL,-1,NULL};
    }
}

