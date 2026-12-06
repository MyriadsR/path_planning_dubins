#include <chk_collision.h>

int main(int argc, char **argv)
{
    const char *first = argc > 1 ? argv[1] : "rrt_elongation1.txt";
    const char *second = argc > 2 ? argv[2] : "rrt_elongation2.txt";
    const char *output = argc > 3 ? argv[3] : "cross_point.txt";
    double (*a)[3] = NULL, (*b)[3] = NULL;
    int na = read_points(first,3,&a), nb = read_points(second,3,&b);
    int conflicts = -1;
    if (na > 0 && nb > 0) {
        FILE *out = fopen(output,"w");
        if (out && !fclose(out)) conflicts = chk_safe_cross_to(a,b,na < nb ? na : nb,5,output);
    }
    free(a);
    free(b);
    if (conflicts < 0) { fprintf(stderr,"Could not check trajectory samples\n"); return 1; }
    printf("sample_pairs_within_radius=%d\n",conflicts);
    return 0;
}
