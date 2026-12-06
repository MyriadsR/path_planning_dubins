#include <route.h>

int reverse_file(const char *source, const char *destination)
{
    FILE *src = fopen(source,"r");
    if (!src) return 0;
    FILE *dst = fopen(destination,"w");
    int ok = dst && reverse(src,dst);
    if (dst && fclose(dst)) ok = 0;
    if (fclose(src)) ok = 0;
    return ok;
}

int read_rectangles(const char *filename, double poly[][MAX_VERTICES][2], int count)
{
    double (*rows)[3] = NULL;
    int n = read_points(filename,2,&rows);
    int ok = n >= 0 && n == 5LL * count;
    for (int i = 0; ok && i < count; ++i) {
        for (int j = 0; j < 5; ++j) memcpy(poly[i][j],rows[5*i+j],2*sizeof(double));
        ok = poly[i][0][0] == poly[i][4][0] && poly[i][0][1] == poly[i][4][1];
    }
    free(rows);
    return ok;
}

int prepare_route(Route *route, const char *waypoints, double initial_yaw, double final_yaw,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right)
{
    double (*points)[3] = NULL;
    int n = read_points(waypoints,2,&points);
    if (n < 2) { free(points); return 0; }
    for (int i = 1; i < n-1; ++i)
        points[i][2] = atan2(points[i+1][1]-points[i][1],points[i+1][0]-points[i][0]);
    points[0][2] = initial_yaw;
    points[n-1][2] = final_yaw;
    Route result = {calloc((size_t)n-1,sizeof(DubinsPlan)),n-1,0};
    ObstacleSet set;
    int ok = obstacle_set_init(&set,poly,count,edges) && result.sections != NULL;
    for (int i = 0; ok && i < n-1; ++i) {
        double dist = hypot(points[i+1][0]-points[i][0],points[i+1][1]-points[i][1]);
        double k = 1/fmax(4,dist/9);
        DubinsPlan *p = &result.sections[i];
        ok = dubins_plan(points[i],points[i+1],k,p) &&
             !obstacle_set_chk_segments(&set,p->shortest.mode,p->shortest.length,3,k,p->start,left,right);
        /* On long pruned straight segments, fall back to the tighter physical
           minimum turning radius (R=4) if the scaled larger radius clips an obstacle. */
        if (!ok && k < 0.25) {
            k = 0.25;
            ok = dubins_plan(points[i],points[i+1],k,p) &&
                 !obstacle_set_chk_segments(&set,p->shortest.mode,p->shortest.length,3,k,p->start,left,right);
        }
        if (ok) result.length += p->cost/k;
    }
    obstacle_set_free(&set);
    free(points);
    if (!ok) { free(result.sections); return 0; }
    free(route->sections);
    *route = result;
    return 1;
}


int write_route(const Route *route, const DubinsSegments paths[], double step, const char *filename)
{
    FILE *out = fopen(filename,"w");
    if (!out || fclose(out)) return 0;
    for (int i = 0; i < route->count; ++i) {
        const DubinsPlan *p = &route->sections[i];
        if (!dubins_write(p,paths ? &paths[i] : &p->shortest,step,filename)) {
            remove(filename);
            return 0;
        }
    }
    return 1;
}

enum { MAX_YAWS = 7 };
typedef struct {
    int count, parent[MAX_YAWS];
    double yaw[MAX_YAWS], score[MAX_YAWS];
    DubinsPlan plan[MAX_YAWS];
} YawLayer;

static void add_yaw(YawLayer *layer, double yaw)
{
    if (layer->count >= MAX_YAWS) return;
    for (int i = 0; i < layer->count; ++i)
        if (fabs(pi2pi(layer->yaw[i]-yaw)) < 1e-9) return;
    layer->yaw[layer->count++] = yaw;
}

static void intermediate_yaws(YawLayer *layer, const double a[], const double b[], const double c[])
{
    double dx = b[0]-a[0], dy = b[1]-a[1], ex = c[0]-b[0], ey = c[1]-b[1];
    double incoming = atan2(dy,dx), outgoing = atan2(ey,ex);
    double first = hypot(dx,dy), second = hypot(ex,ey);
    /* A shorter neighboring segment has less room to change heading. */
    double bisector = incoming + pi2pi(outgoing-incoming)*first/(first+second);
    add_yaw(layer,bisector);
    add_yaw(layer,outgoing);
    add_yaw(layer,incoming);
    add_yaw(layer,bisector+0.12);
    add_yaw(layer,bisector-0.12);
    add_yaw(layer,bisector+0.28);
    add_yaw(layer,bisector-0.28);
}

/* The maximum projection of an arc is at an endpoint or at the radial
   direction of the plane normal. Evaluate the complete curve, including
   arcs crossing the -pi/pi seam. */
static double curve_margin(const DubinsPlan *p, const SafePolytope *cell)
{
    double pose[3], radius = 1/p->curvature;
    memcpy(pose,p->start,sizeof(pose));
    double margin = sfc_polytope_margin(cell,pose);
    for (int i = 0; i < 3; ++i) {
        int mode = p->shortest.mode[i];
        double sweep = p->shortest.length[i], end[3];
        NewPoseGet(mode,sweep,p->curvature,pose,end);
        margin = fmin(margin,sfc_polytope_margin(cell,end));
        if (mode != DUBINS_S && sweep > 0) {
            int sign = mode == DUBINS_L ? 1 : -1;
            double radial = pose[2]-sign*M_PI/2;
            double cx = pose[0]-radius*cos(radial), cy = pose[1]-radius*sin(radial);
            for (int j = 0; j < cell->plane_count; ++j) {
                const double *a = cell->a[j];
                double delta = fmod(sign*(atan2(a[1],a[0])-radial),2*M_PI);
                if (delta < 0) delta += 2*M_PI;
                if (delta <= sweep) margin = fmin(margin,cell->b[j]-a[0]*cx-a[1]*cy-radius);
            }
        }
        memcpy(pose,end,sizeof(pose));
    }
    return margin;
}

static const SafePolytope *segment_cell(const SafeCorridor *c, const double a[], const double b[])
{
    const SafePolytope *best = NULL;
    double best_margin = -INFINITY;
    for (int i = 0; i < c->count; ++i) {
        const SafePolytope *p = &c->polytopes[i];
        double m = fmin(sfc_polytope_margin(p,a),sfc_polytope_margin(p,b));
        if (m >= -1e-9 && m > best_margin) { best = p; best_margin = m; }
    }
    return best;
}

int prepare_route_corridor(Route *route, const double w[][2], int n, double initial_yaw,
    double final_yaw, const ObstacleSet *set, const SafeCorridor *c, double left, double right)
{
    if (!route || !w || n < 2 || !set || !c || !c->polytopes || c->count < 1 ||
        !isfinite(initial_yaw) || !isfinite(final_yaw) || !(left >= 0 && right >= 0) ||
        !isfinite(left+right)) return 0;
    for (int i = 0; i < n; ++i)
        if (!isfinite(w[i][0]) || !isfinite(w[i][1]) ||
            (i && w[i][0] == w[i-1][0] && w[i][1] == w[i-1][1])) return 0;
    YawLayer *layers = calloc((size_t)n,sizeof(*layers));
    if (!layers) return 0;
    add_yaw(layers,initial_yaw);
    Route result = {.count=n-1};
    for (int i = 1; i < n; ++i) {
        YawLayer *before = &layers[i-1], *after = &layers[i];
        if (i == n-1) add_yaw(after,final_yaw);
        else intermediate_yaws(after,w[i-1],w[i],w[i+1]);
        const SafePolytope *cell = segment_cell(c,w[i-1],w[i]);
        if (!cell) goto fail;
        double dist = hypot(w[i][0]-w[i-1][0],w[i][1]-w[i-1][1]);
        double nominal = fmax(4,dist/9);
        double radii[] = {nominal,fmax(4,fmin(nominal,cell->inscribed_r)),4};
        int reachable = 0;
        for (int j = 0; j < after->count; ++j) {
            after->score[j] = INFINITY;
            double goal[] = {w[i][0],w[i][1],after->yaw[j]};
            for (int k = 0; k < before->count; ++k) {
                if (!isfinite(before->score[k])) continue;
                double start[] = {w[i-1][0],w[i-1][1],before->yaw[k]};
                for (int r = 0; r < 3; ++r) {
                    if (r && radii[r] == radii[r-1]) continue;
                    DubinsPlan plan;
                    double curvature = 1/radii[r];
                    if (!dubins_plan(start,goal,curvature,&plan) ||
                        obstacle_set_chk_segments(set,plan.shortest.mode,plan.shortest.length,3,
                                                  curvature,start,left,right)) continue;
                    double margin = curve_margin(&plan,cell);
                    double score = before->score[k]+plan.cost/curvature + 0.35*fmax(0,2-margin);
                    if (score < after->score[j]) {
                        after->score[j] = score;
                        after->plan[j] = plan;
                        after->parent[j] = k;
                        reachable = 1;
                    }
                }
            }
        }
        if (!reachable) goto fail;
    }
    result.sections = calloc((size_t)n-1,sizeof(*result.sections));
    if (!result.sections) goto fail;
    int state = 0;
    for (int i = n-1; i > 0; --i) {
        DubinsPlan p = layers[i].plan[state];
        result.sections[i-1] = p;
        result.length += p.cost/p.curvature;
        state = layers[i].parent[state];
    }
    free(layers);
    free(route->sections);
    *route = result;
    return 1;
fail:
    free(layers);
    return 0;
}
