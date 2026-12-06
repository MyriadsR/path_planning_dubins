#include "route_internal.h"
#include <rrt_planner.h>
#include <errno.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#include <process.h>
#define make_directory(path) _mkdir(path)
#define remove_directory(path) _rmdir(path)
#define process_id() _getpid()
#else
#include <unistd.h>
#define make_directory(path) mkdir(path,0700)
#define remove_directory(path) rmdir(path)
#define process_id() getpid()
#endif

/* Generate all twelve files in a per-run directory. Publish a complete
   verified group and restore the previous outputs if any rename fails. */
static const char *const outputs[] = {"output", "output_reverse", "output_rrt_dubins", "rrt_elongation"};
enum { FILE_COUNT = 12 };

static void output_names(const char *dir, int index, char staged[128], char final[64], char backup[128])
{
    snprintf(final,64,"%s%d.txt",outputs[index/3],index%3);
    snprintf(staged,128,"%s/%s",dir,final);
    snprintf(backup,128,"%s/prior-%d",dir,index);
}

static int publish_group(const char *dir)
{
    const char *lock = ".collaboration-publish";
    if (make_directory(lock)) { perror(lock); return 0; }
    int saved[FILE_COUNT] = {0}, published = 0;
    char staged[128], final[64], backup[128];
    for (int i = 0; i < FILE_COUNT; ++i) {
        output_names(dir,i,staged,final,backup);
        struct stat existing;
        if (stat(final,&existing) == 0) {
            if (!S_ISREG(existing.st_mode) || rename(final,backup)) break;
            saved[i] = 1;
        } else if (errno != ENOENT) break;
        if (rename(staged,final)) break;
        ++published;
    }
    int ok = published == FILE_COUNT;
    for (int i = 0; i < FILE_COUNT; ++i) {
        output_names(dir,i,staged,final,backup);
        if (ok) {
            if (saved[i]) remove(backup);
        } else {
            if (i < published) remove(final);
            if (saved[i] && rename(backup,final)) perror(backup);
        }
    }
    if (remove_directory(lock)) perror(lock);
    return ok;
}


static int write_waypoints(const char *file, const double w[][2], int n, int reverse_order)
{
    FILE *f = fopen(file,"w");
    if (!f) return 0;
    int ok = 1;
    for (int i = 0; ok && i < n; ++i) {
        int k = reverse_order ? n-1-i : i;
        ok = fprintf(f,"%.17g %.17g\n",w[k][0],w[k][1]) >= 0;
    }
    return fclose(f) == 0 && ok;
}

static int plan_route(const char *dir, int i, Route *route, const ObstacleSet *set,
                      int group_attempt, int *rrt_calls)
{
    Node start = {0,50*i,NULL,0}, goal = {100,20+30*i,NULL,0};
    double final = i == 0 ? -M_PI/4 : M_PI/4;
    char raw[128], reversed[128], smooth[128];
    snprintf(raw,sizeof(raw),"%s/output%d.txt",dir,i);
    snprintf(reversed,sizeof(reversed),"%s/output_reverse%d.txt",dir,i);
    snprintf(smooth,sizeof(smooth),"%s/output_rrt_dubins%d.txt",dir,i);
    const double angle = 80*M_PI/180;
    /* Start compact. A failed smoothing or group check asks for additional
       clearance on both sides of the next skeleton. */
    const double buffer[] = {0,1.5,3};
    for (int attempt = 0; attempt < 3; ++attempt) {
        double extra = buffer[(group_attempt-1+attempt)%3];
        Point skeleton[MAX_NODES];
        double w[MAX_NODES][2];
        ++*rrt_calls;
        int n = rrt_search_points(start,goal,set,3+extra,1+extra,skeleton,25,0,100,0,100,angle,1);
        if (n < 2) continue;
        for (int j = 0; j < n; ++j) { w[j][0] = skeleton[j].x; w[j][1] = skeleton[j].y; }
        SafeCorridor corridor = {0};
        if (!sfc_build_corridor(set,w,n,0,100,0,100,1,&corridor) &&
            !sfc_build_corridor(set,w,n,0,100,0,100,0,&corridor)) continue;
        int m = sfc_optimize_waypoints(&corridor,set,w,n,3,1,4+extra,angle);
        int ok = m >= 2 && prepare_route_corridor(route,w,m,0,final,set,&corridor,3,1);
        /* A feasible polygonal shortcut may remove a useful turn waypoint.
           Try headings on the original skeleton before resampling a tree. */
        if (!ok) {
            m = n;
            for (int j = 0; j < n; ++j) { w[j][0] = skeleton[j].x; w[j][1] = skeleton[j].y; }
            ok = prepare_route_corridor(route,w,m,0,final,set,&corridor,3,1);
        }
        sfc_free_corridor(&corridor);
        if (ok) return write_waypoints(raw,w,m,1) && write_waypoints(reversed,w,m,0) &&
                       write_route(route,NULL,0.01,smooth);
    }
    fprintf(stderr,"No complete collision-free route for aircraft %d\n",i);
    return 0;
}

static int plan_group(const char *dir, const ObstacleSet *set, Route routes[3],
                      unsigned *replan, int attempt, int *rrt_calls)
{
    char names[3][128];
    double target = 0;
    for (int i = 0; i < 3; ++i) {
        if (*replan & (1u<<i)) {
            if (!plan_route(dir,i,&routes[i],set,attempt,rrt_calls)) return 0;
            *replan &= ~(1u<<i);
        }
        target = fmax(target,routes[i].length);
    }
    /* A changed target changes every extension. Verify the entire group
       again, even when some initial routes were reused. */
    for (int i = 0; i < 3; ++i) {
        snprintf(names[i],sizeof(names[i]),"%s/rrt_elongation%d.txt",dir,i);
        if (!synchronize_with_set(&routes[i],target,set,3,1,0.01,names[i])) {
            fprintf(stderr,"Unable to allocate a safe extension for aircraft %d\n",i);
            *replan |= 1u<<i;
            return 0;
        }
        printf("aircraft=%d sections=%d original=%.9f target=%.9f\n",i,routes[i].count,routes[i].length,target);
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = i+1; j < 3; ++j) {
            double minimum = NAN;
            int conflicts = check_route_pair(names[i],names[j],5,&minimum);
            printf("pair=%d,%d minimum_distance=%.9f conflict_intervals=%d\n",i,j,minimum,conflicts);
            if (conflicts != 0) *replan |= (1u<<i)|(1u<<j);
        }
    }
    return *replan == 0;
}

int main(int argc, char **argv)
{
    const char *obs = argc > 1 ? argv[1] : "obs.txt";
    unsigned seed = argc > 2 ? (unsigned)strtoul(argv[2],NULL,10) : (unsigned)time(NULL);
    srand(seed);
    double (*rows)[3] = NULL;
    int n = read_points(obs,2,&rows);
    int count = n > 0 ? n/5 : 0;
    double (*poly)[MAX_VERTICES][2] = calloc((size_t)count,sizeof(*poly));
    int *edges = calloc((size_t)count,sizeof(*edges));
    int valid = n >= 0 && n%5 == 0 && (!count || (edges && poly));
    for (int i = 0; valid && i < count; ++i) {
        edges[i] = 4;
        for (int j = 0; j <= 4; ++j) memcpy(poly[i][j],rows[5*i+j],sizeof(poly[i][j]));
        valid = poly[i][0][0] == poly[i][4][0] && poly[i][0][1] == poly[i][4][1];
    }
    free(rows);
    ObstacleSet set;
    if (!valid || !obstacle_set_init(&set,poly,count,edges)) {
        fprintf(stderr,"Invalid obstacle file %s\n",obs);
        free(poly);
        free(edges);
        return 1;
    }
    char dir[64];
    for (unsigned suffix = 0;; ++suffix) {
        snprintf(dir,sizeof(dir),".collaboration-%ld-%u",(long)process_id(),suffix);
        if (make_directory(dir) == 0) break;
        if (errno != EEXIST || suffix == 999) {
            perror(dir);
            obstacle_set_free(&set);
            free(poly);
            free(edges);
            return 1;
        }
    }
    int ok = 0, rrt_calls = 0;
    Route routes[3] = {0};
    unsigned replan = 7;
    for (int attempt = 1; attempt <= 12; ++attempt) {
        if (attempt%4 == 0) replan = 7; /* Escape a repeatedly infeasible common length. */
        printf("seed=%u attempt=%d\n",seed,attempt);
        if (plan_group(dir,&set,routes,&replan,attempt,&rrt_calls)) {
            ok = publish_group(dir);
            if (!ok) fprintf(stderr,"Failed to publish verified outputs\n");
            break;
        }
        if (attempt == 12) fprintf(stderr,"No verified group plan in 12 attempts\n");
    }
    for (int i = 0; i < FILE_COUNT; ++i) {
        char staged[128], final[64], backup[128];
        output_names(dir,i,staged,final,backup);
        remove(staged);
    }
    if (remove_directory(dir)) perror(dir);
    printf("rrt_calls=%d\n",rrt_calls);
    for (int i = 0; i < 3; ++i) free(routes[i].sections);
    obstacle_set_free(&set);
    free(poly);
    free(edges);
    return !ok;
}
