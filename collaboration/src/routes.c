#include <collaboration.h>

int synchronize_route(const Route *route, double target, double poly[][MAX_VERTICES][2], int count,
    int edges[], double left, double right, double step, const char *filename)
{
    if (!route || route->count < 1 || !isfinite(target) || target < route->length-1e-9) return 0;
    double extra = fmax(0,target-route->length);
    int n = route->count;
    if (extra <= 1e-9) {
        for (int i = 0; i < n; ++i) {
            const DubinsPlan *p = &route->sections[i];
            if (chk_dubins_collision(p->shortest.mode,p->shortest.length,p->curvature,p->start,
                                     poly,count,edges,left,right)) return 0;
        }
        return write_route(route,NULL,step,filename);
    }
    int *dir = calloc(n,sizeof(*dir));
    double *capacity = calloc(n,sizeof(*capacity)), *allocation = calloc(n,sizeof(*allocation));
    DubinsSegments *paths = calloc(n,sizeof(*paths));
    int ok = dir && capacity && allocation && paths;
    for (int i = 0; ok && i < n; ++i) {
        const DubinsPlan *p = &route->sections[i];
        double line[2][2] = {{p->start[0],p->start[1]},{p->goal[0],p->goal[1]}};
        dir[i] = p->type == O3 ? judge_elong_dir(line,poly,count,edges,10/p->curvature) : ELON_L;
        capacity[i] = plan_tolerance(p,dir[i],poly,count,edges,left,right,extra,1);
    }
    if (ok) ok = water_fill(capacity,n,extra,allocation);
    for (int i = 0; ok && i < n; ++i) {
        const DubinsPlan *p = &route->sections[i];
        ok = dubins_extend(p,allocation[i]*p->curvature,dir[i],&paths[i]) &&
             !chk_segments_collision(paths[i].mode,paths[i].length,paths[i].count,p->curvature,
                                     p->start,poly,count,edges,left,right);
    }
    if (ok) ok = write_route(route,paths,step,filename);
    free(dir);
    free(capacity);
    free(allocation);
    free(paths);
    return ok;
}

typedef struct {
    double (*points)[3];
    int n, index;
    double x, y, vx, vy, next;
} Motion;

/* Parameterize each sampled polyline by distance traveled at unit speed.
   An aircraft remains at its destination after its last edge. */
static void next_edge(Motion *m, double now)
{
    while (m->index < m->n-1) {
        const double *a = m->points[m->index++], *b = m->points[m->index];
        m->x = a[0];
        m->y = a[1];
        double dx = b[0]-a[0], dy = b[1]-a[1], length = hypot(dx,dy);
        if (now+length <= now) continue;
        m->vx = dx/length;
        m->vy = dy/length;
        m->next = now+length;
        return;
    }
    m->x = m->points[m->n-1][0];
    m->y = m->points[m->n-1][1];
    m->vx = m->vy = 0;
    m->next = INFINITY;
}

int check_route_pair(const char *first, const char *second, double radius, double *minimum)
{
    Motion m[2] = {0};
    m[0].n = read_points(first,3,&m[0].points);
    m[1].n = read_points(second,3,&m[1].points);
    int conflicts = -1;
    if (m[0].n > 0 && m[1].n > 0 && minimum && radius >= 0) {
        conflicts = 0;
        *minimum = DBL_MAX;
        double now = 0;
        next_edge(&m[0],now);
        next_edge(&m[1],now);
        for (;;) {
            double end = fmin(m[0].next,m[1].next);
            double duration = isfinite(end) ? end-now : 0;
            double dx = m[0].x-m[1].x, dy = m[0].y-m[1].y;
            double vx = m[0].vx-m[1].vx, vy = m[0].vy-m[1].vy;
            double speed2 = vx*vx+vy*vy;
            double t = speed2 ? fmax(0,fmin(duration,-(dx*vx+dy*vy)/speed2)) : 0;
            double a[1][3] = {{m[0].x+t*m[0].vx,m[0].y+t*m[0].vy,0}};
            double b[1][3] = {{m[1].x+t*m[1].vx,m[1].y+t*m[1].vy,0}};
            *minimum = fmin(*minimum,hypot(a[0][0]-b[0][0],a[0][1]-b[0][1]));
            conflicts += chk_safe_cross(a,b,1,radius);
            if (!isfinite(end)) break;
            for (int j = 0; j < 2; ++j) {
                if (m[j].next == end) next_edge(&m[j],end);
                else {
                    m[j].x += duration*m[j].vx;
                    m[j].y += duration*m[j].vy;
                }
            }
            now = end;
        }
    }
    free(m[0].points);
    free(m[1].points);
    return conflicts;
}
