#include "route_internal.h"

int synchronize_with_set(const Route *route, double target, const ObstacleSet *set, double left, double right, double step, const char *filename)
{
    if (!route || route->count < 1 || !isfinite(target) || target < route->length-1e-9) return 0;
    double extra = fmax(0,target-route->length);
    int n = route->count;
    if (extra <= 1e-9) {
        for (int i = 0; i < n; ++i) {
            const DubinsPlan *p = &route->sections[i];
            if (obstacle_set_chk_segments(set,p->shortest.mode,p->shortest.length,3,p->curvature,p->start,
                                     left,right)) return 0;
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
        dir[i] = p->type == O3 ? obstacle_set_judge_elong_dir(set,line,10/p->curvature) : ELON_L;
        capacity[i] = plan_tolerance_set(p,dir[i],set,left,right,extra,1);
        if (p->type == O3 && capacity[i] < extra) {
            int alt = dir[i] == ELON_L ? ELON_R : ELON_L;
            double alt_cap = plan_tolerance_set(p,alt,set,left,right,extra,1);
            if (alt_cap > capacity[i]) {
                dir[i] = alt;
                capacity[i] = alt_cap;
            }
        }
    }
    if (ok) ok = water_fill(capacity,n,extra,allocation);
    for (int i = 0; ok && i < n; ++i) {
        const DubinsPlan *p = &route->sections[i];
        ok = dubins_extend(p,allocation[i]*p->curvature,dir[i],&paths[i]) &&
             !obstacle_set_chk_segments(set,paths[i].mode,paths[i].length,paths[i].count,p->curvature,
                                     p->start,left,right);
    }
    if (ok) ok = write_route(route,paths,step,filename);
    free(dir);
    free(capacity);
    free(allocation);
    free(paths);
    return ok;
}

int synchronize_route(const Route *route, double target, double poly[][MAX_VERTICES][2], int count,
    int edges[], double left, double right, double step, const char *filename)
{
    ObstacleSet set;
    if (!obstacle_set_init(&set,poly,count,edges)) return 0;
    int result = synchronize_with_set(route,target,&set,left,right,step,filename);
    obstacle_set_free(&set);
    return result;
}

enum { MOTION_BLOCK = 32 };

typedef struct { double x, y, vx, vy, end; } MotionEdge;
typedef struct { double xmin, xmax, ymin, ymax; int last; } MotionBlock;
typedef struct {
    MotionEdge *edges;
    MotionBlock *blocks;
    int index;
    double x, y;
} Motion;

static int prepare_motion(Motion *m, const double points[][3], int n)
{
    m->edges = calloc((size_t)n,sizeof(*m->edges));
    m->blocks = calloc(1+(size_t)(n-1)/MOTION_BLOCK,sizeof(*m->blocks));
    if (!m->edges || !m->blocks) return 0;
    int count = 0;
    double now = 0;
    for (int i = 0; i < n; ++i) {
        double x = points[i][0], y = points[i][1];
        if (!isfinite(x) || !isfinite(y)) return 0;
        double bx = x, by = y;
        MotionEdge e = {x,y,0,0,INFINITY}; /* Stationary after arrival. */
        if (i+1 < n) {
            bx = points[i+1][0];
            by = points[i+1][1];
            double dx = bx-x, dy = by-y, length = hypot(dx,dy);
            e.end = now+length;
            if (!isfinite(e.end)) return 0;
            if (e.end <= now) continue;
            e.vx = dx/length;
            e.vy = dy/length;
            now = e.end;
        }
        MotionBlock *b = &m->blocks[count/MOTION_BLOCK];
        if (count%MOTION_BLOCK == 0) *b = (MotionBlock){x,x,y,y,count};
        b->xmin = fmin(b->xmin,fmin(x,bx));
        b->xmax = fmax(b->xmax,fmax(x,bx));
        b->ymin = fmin(b->ymin,fmin(y,by));
        b->ymax = fmax(b->ymax,fmax(y,by));
        b->last = count;
        m->edges[count++] = e;
    }
    m->x = m->edges[0].x;
    m->y = m->edges[0].y;
    return 1;
}

static void move_for(Motion *m, double dt)
{
    m->x += dt*m->edges[m->index].vx;
    m->y += dt*m->edges[m->index].vy;
}

static void advance(Motion *m, double now, double end)
{
    if (m->edges[m->index].end == end) {
        ++m->index;
        m->x = m->edges[m->index].x;
        m->y = m->edges[m->index].y;
    } else move_for(m,end-now);
}

/* Seek directly to the surviving edge. Replay just the additions on that
   edge in their original order, retaining the scalar solver's rounding. */
static void skip_to(Motion *m, const MotionEdge other[], int first, double now, double end)
{
    while (m->edges[m->index].end <= end) {
        now = m->edges[m->index++].end;
        m->x = m->edges[m->index].x;
        m->y = m->edges[m->index].y;
    }
    if (now == end) return;
    while (other[first].end <= now) ++first;
    for (; other[first].end < end; ++first) {
        move_for(m,other[first].end-now);
        now = other[first].end;
    }
    move_for(m,end-now);
}

static double interval_minimum(const Motion *a, const Motion *b, double dt)
{
    MotionEdge ea = a->edges[a->index], eb = b->edges[b->index];
    double dx = a->x-b->x, dy = a->y-b->y, vx = ea.vx-eb.vx, vy = ea.vy-eb.vy;
    double speed2 = vx*vx+vy*vy;
    double t = speed2 ? fmax(0,fmin(dt,-(dx*vx+dy*vy)/speed2)) : 0;
    double ax = a->x+t*ea.vx, ay = a->y+t*ea.vy;
    double bx = b->x+t*eb.vx, by = b->y+t*eb.vy;
    return hypot(ax-bx,ay-by);
}

static int compare_motion(Motion *a, Motion *b, double radius, double *minimum, double roundoff)
{
    double now = 0;
    int conflicts = 0;
    *minimum = DBL_MAX;
    for (;;) {
        MotionBlock ba = a->blocks[a->index/MOTION_BLOCK], bb = b->blocks[b->index/MOTION_BLOCK];
        double end = fmin(a->edges[ba.last].end,b->edges[bb.last].end);
        double gap = fmax(fmax(ba.xmin-bb.xmax,bb.xmin-ba.xmax),
                          fmax(ba.ymin-bb.ymax,bb.ymin-ba.ymax));
        double scale = fmax(fmax(fabs(ba.xmin),fabs(ba.xmax)),fmax(fabs(bb.xmin),fabs(bb.xmax)));
        scale = fmax(scale,fmax(fmax(fabs(ba.ymin),fabs(ba.ymax)),fmax(fabs(bb.ymin),fabs(bb.ymax))));
        if (isfinite(end) && gap > fmax(radius,*minimum)+roundoff*fmax(1,fmax(end,scale))) {
            int first = a->index;
            skip_to(a,b->edges,b->index,now,end);
            skip_to(b,a->edges,first,now,end);
            now = end;
            continue;
        }
        do {
            double event = fmin(a->edges[a->index].end,b->edges[b->index].end);
            double distance = interval_minimum(a,b,isfinite(event) ? event-now : 0);
            *minimum = fmin(*minimum,distance);
            conflicts += distance <= radius;
            if (!isfinite(event)) return conflicts;
            advance(a,now,event);
            advance(b,now,event);
            now = event;
        } while (now < end);
    }
}

int check_trajectory_pair(const double a[][3], int na, const double b[][3], int nb,
    double radius, double *minimum)
{
    if (!a || !b || na < 1 || nb < 1 || !minimum || !(radius >= 0)) return -1;
    Motion ma = {0}, mb = {0};
    int conflicts = -1;
    if (prepare_motion(&ma,a,na) && prepare_motion(&mb,b,nb))
        conflicts = compare_motion(&ma,&mb,radius,minimum,16*DBL_EPSILON*(na+(double)nb));
    free(ma.edges);
    free(ma.blocks);
    free(mb.edges);
    free(mb.blocks);
    return conflicts;
}

int check_route_pair(const char *first, const char *second, double radius, double *minimum)
{
    double (*a)[3] = NULL, (*b)[3] = NULL;
    int na = read_points(first,3,&a), nb = read_points(second,3,&b);
    int conflicts = check_trajectory_pair(a,na,b,nb,radius,minimum);
    free(a);
    free(b);
    return conflicts;
}
