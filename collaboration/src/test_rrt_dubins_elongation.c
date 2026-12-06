#include <collaboration.h>

int main(int argc, char **argv)
{
    const char *obs = argc > 1 ? argv[1] : SAMPLE_OBSTACLES;
    const char *inputs = argc > 2 ? argv[2] : ".";
    double initial[] = {M_PI/4,0,7*M_PI/4}, final[] = {7*M_PI/4,0,M_PI/4};
    double poly[6][MAX_VERTICES][2], target = 0;
    int edges[] = {4,4,4,4,4,4};
    Route routes[3] = {0};
    int ok = read_rectangles(obs,poly,6);
    for (int i = 0; ok && i < 3; ++i) {
        char name[1024];
        ok = snprintf(name,sizeof(name),"%s/output_reverse%d.txt",inputs,i) < (int)sizeof(name) &&
             prepare_route(&routes[i],name,initial[i],final[i],poly,6,edges,3,1);
        if (!ok) fprintf(stderr,"Cannot fit a collision-free curve to waypoints for route %d\n",i);
        target = fmax(target,routes[i].length);
    }
    for (int i = 0; ok && i < 3; ++i) {
        char name[64];
        snprintf(name,sizeof(name),"rrt_elongation%d.txt",i);
        ok = synchronize_route(&routes[i],target,poly,6,edges,3,1,0.01,name);
    }
    for (int i = 0; i < 3; ++i) free(routes[i].sections);
    if (!ok) fprintf(stderr,"Recorded routes could not be synchronized safely\n");
    return !ok;
}
