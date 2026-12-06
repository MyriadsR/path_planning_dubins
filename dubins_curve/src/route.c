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
    int ok = result.sections != NULL;
    for (int i = 0; ok && i < n-1; ++i) {
        double dist = hypot(points[i+1][0]-points[i][0],points[i+1][1]-points[i][1]);
        double k = 1/fmax(4,dist/9);
        DubinsPlan *p = &result.sections[i];
        ok = dubins_plan(points[i],points[i+1],k,p) &&
             !chk_dubins_collision(p->shortest.mode,p->shortest.length,k,p->start,poly,count,edges,left,right);
        if (ok) result.length += p->cost/k;
    }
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
