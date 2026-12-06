#include <collaboration.h>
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


static int plan_route(const char *dir, int i, Route *route, double poly[][MAX_VERTICES][2], int edges[])
{
    Node start = {0,50*i,NULL,0}, goal = {100,20+30*i,NULL,0};
    double final = i == 0 ? -M_PI/4 : M_PI/4;
    char raw[128], reversed[128], smooth[128];
    snprintf(raw,sizeof(raw),"%s/output%d.txt",dir,i);
    snprintf(reversed,sizeof(reversed),"%s/output_reverse%d.txt",dir,i);
    snprintf(smooth,sizeof(smooth),"%s/output_rrt_dubins%d.txt",dir,i);
    for (int left = 10; left >= 0; --left) {
        for (int attempt = 0; attempt < 5; ++attempt) {
            if (!rrt_star_geo(start,goal,poly,6,edges,left,2,raw,25,0,100,0,100,80*M_PI/180)) continue;
            if (!reverse_file(raw,reversed)) return 0;
            if (prepare_route(route,reversed,0,final,poly,6,edges,3,1))
                return write_route(route,NULL,0.01,smooth);
        }
    }
    fprintf(stderr,"No complete collision-free route for aircraft %d\n",i);
    return 0;
}

static int plan_group(const char *dir, double poly[][MAX_VERTICES][2], int edges[])
{
    Route routes[3] = {0};
    char names[3][128];
    double target = 0;
    int ok = 1;
    for (int i = 0; ok && i < 3; ++i) {
        ok = plan_route(dir,i,&routes[i],poly,edges);
        target = fmax(target,routes[i].length);
    }
    for (int i = 0; ok && i < 3; ++i) {
        snprintf(names[i],sizeof(names[i]),"%s/rrt_elongation%d.txt",dir,i);
        ok = synchronize_route(&routes[i],target,poly,6,edges,3,1,0.01,names[i]);
        if (!ok) fprintf(stderr,"Unable to allocate a safe extension for aircraft %d\n",i);
        else printf("aircraft=%d sections=%d original=%.9f target=%.9f\n",i,routes[i].count,routes[i].length,target);
    }
    if (ok) {
        for (int i = 0; i < 3; ++i) {
            for (int j = i+1; j < 3; ++j) {
                double minimum = NAN;
                int conflicts = check_route_pair(names[i],names[j],5,&minimum);
                printf("pair=%d,%d minimum_distance=%.9f conflict_intervals=%d\n",i,j,minimum,conflicts);
                if (conflicts != 0) ok = 0;
            }
        }
    }
    for (int i = 0; i < 3; ++i) free(routes[i].sections);
    return ok;
}

int main(int argc, char **argv)
{
    const char *obs = argc > 1 ? argv[1] : "obs.txt";
    unsigned seed = argc > 2 ? (unsigned)strtoul(argv[2],NULL,10) : (unsigned)time(NULL);
    srand(seed);
    double poly[6][MAX_VERTICES][2];
    int edges[6] = {4,4,4,4,4,4};
    if (!read_rectangles(obs,poly,6)) { fprintf(stderr,"Invalid obstacle file %s\n",obs); return 1; }
    char dir[64];
    for (unsigned suffix = 0;; ++suffix) {
        snprintf(dir,sizeof(dir),".collaboration-%ld-%u",(long)process_id(),suffix);
        if (make_directory(dir) == 0) break;
        if (errno != EEXIST || suffix == 999) { perror(dir); return 1; }
    }
    int ok = 0;
    for (int attempt = 1; attempt <= 12; ++attempt) {
        printf("seed=%u attempt=%d\n",seed,attempt);
        if (plan_group(dir,poly,edges)) {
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
    return !ok;
}
