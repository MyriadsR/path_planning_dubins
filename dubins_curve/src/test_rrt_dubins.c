#include <route.h>

int main(int argc, char **argv)
{
    const char *source = argc > 1 ? argv[1] : SAMPLE_RECORDS;
    char obs[1024];
    if (snprintf(obs,sizeof(obs),"%s/obs.txt",source) >= (int)sizeof(obs)) return 1;
    double poly[6][MAX_VERTICES][2];
    int edges[6] = {4,4,4,4,4,4};
    double initial[] = {M_PI/4,0,7*M_PI/4}, final[] = {7*M_PI/4,0,M_PI/4};
    if (!read_rectangles(obs,poly,6)) return 1;
    for (int i = 0; i < 3; ++i) {
        char src[1024], reversed[64], output[64];
        if (snprintf(src,sizeof(src),"%s/output%d.txt",source,i) >= (int)sizeof(src)) return 1;
        snprintf(reversed,sizeof(reversed),"output_reverse%d.txt",i);
        snprintf(output,sizeof(output),"output_rrt_dubins%d.txt",i);
        Route route = {0};
        int ok = reverse_file(src,reversed) && prepare_route(&route,reversed,initial[i],final[i],poly,6,edges,1,1) &&
                 write_route(&route,NULL,0.01,output);
        free(route.sections);
        if (!ok) { fprintf(stderr,"Could not smooth route %d\n",i); return 1; }
    }
    return 0;
}
