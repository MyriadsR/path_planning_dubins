#include "check.h"
#include <collaboration.h>

static void allocation(void)
{
    double cap[] = {1,3,9,20}, a[4];
    CHECK(water_fill(cap,4,22,a));
    CHECK(a[0] == 1 && a[1] == 3 && a[2] == 9 && a[3] == 9);
    CHECK(!water_fill(cap,4,40,a));
    CHECK(a[0] == 1 && a[1] == 3 && a[2] == 9 && a[3] == 20);
    CHECK(water_fill(NULL,0,0,NULL) && !water_fill(NULL,0,1,NULL));
    CHECK(water_fill(cap,4,0,a) && sum(a,4) == 0);
    double k = .25, s[] = {0,0,0}, g[] = {20,0,0};
    DubinsPlan plan;
    CHECK(dubins_plan(s,g,k,&plan));
    Route route = {&plan,1,plan.cost/k};
    CHECK(synchronize_route(&route,25,NULL,0,NULL,0,0,.002,"one_section.txt"));
    double (*rows)[3];
    int n = read_points("one_section.txt",3,&rows);
    CHECK(n > 1);
    CLOSE(cal_length(rows,n-1),25,1e-5);
    free(rows);
}

static void crossings(void)
{
    FILE *file = fopen("cross_a.txt","w");
    CHECK(file && fputs("-1 0 0\n1 0 0\n",file) >= 0 && !fclose(file));
    file = fopen("cross_b.txt","w");
    CHECK(file && fputs("0 -1 0\n0 -0.9 0\n0 -0.9 0\n0 1 0\n",file) >= 0 && !fclose(file));
    double minimum;
    CHECK(check_route_pair("cross_a.txt","cross_b.txt",.01,&minimum) > 0);
    CHECK(minimum < 1e-12);
    double a[][3] = {{0,0,0},{1,0,0}}, b[][3] = {{0,1,0},{1,0,0}};
    CHECK(chk_safe_cross(a,b,2,.1) == 1);
    CHECK(chk_safe_cross_to(a,b,2,.1,"missing_directory/bad.txt") == -1);
    CHECK(check_route_pair("missing_file","cross_b.txt",1,&minimum) == -1);
}

static void verify_group(const char *obs)
{
    int edges[] = {4,4,4,4,4,4};
    double poly[6][MAX_VERTICES][2], max_position = 0, max_angle = 0;
    double shortest = DBL_MAX, longest = 0;
    double minimum = DBL_MAX;
    char name[3][64];
    CHECK(read_rectangles(obs,poly,6));
    for (int i = 0; i < 3; ++i) {
        snprintf(name[i],sizeof(name[i]),"rrt_elongation%d.txt",i);
        double (*rows)[3];
        int n = read_points(name[i],3,&rows);
        CHECK(n > 2);
        max_position = fmax(max_position,hypot(rows[0][0],rows[0][1]-50*i));
        max_position = fmax(max_position,hypot(rows[n-1][0]-100,rows[n-1][1]-20-30*i));
        max_angle = fmax(max_angle,fabs(pi2pi(rows[n-1][2]-(i ? M_PI/4 : -M_PI/4))));
        CLOSE(pi2pi(rows[0][2]),0,1e-12);
        for (int j = 1; j < n; ++j) {
            double line[][2] = {{rows[j-1][0],rows[j-1][1]},{rows[j][0],rows[j][1]}};
            CHECK(hypot(line[1][0]-line[0][0],line[1][1]-line[0][1]) < .2);
            CHECK(!chk_line_exp_collision(line,poly,6,edges,0));
        }
        double measured = cal_length(rows,n-1);
        printf("aircraft=%d samples=%d measured_length=%.9f\n",i,n,measured);
        shortest = fmin(shortest,measured);
        longest = fmax(longest,measured);
        free(rows);
        for (int j = 0; j < i; ++j) {
            double d;
            CHECK(check_route_pair(name[j],name[i],5,&d) == 0);
            minimum = fmin(minimum,d);
        }
    }
    printf("position_error=%.3g heading_error=%.3g sampled_length_spread=%.9g minimum_separation=%.9g\n",
           max_position,max_angle,longest-shortest,minimum);
    CHECK(max_position < 1e-9 && max_angle < 1e-10 && longest-shortest < .001 && minimum > 5);
}

static void verify_paper(double curvature)
{
    double min_length = DBL_MAX, max_length = 0;
    for (int i = 0; i < 6; ++i) {
        char filename[48];
        snprintf(filename,sizeof(filename),"output%d.txt",i);
        double (*base)[3], (*extended)[3];
        int n = read_points(filename,3,&base);
        snprintf(filename,sizeof(filename),"output_elongation%d.txt",i);
        int m = read_points(filename,3,&extended);
        CHECK(n > 1 && m > 1);
        for (int j = 0; j < 3; ++j) {
            double delta = extended[m-1][j]-base[n-1][j];
            CLOSE(j == 2 ? pi2pi(delta) : delta,0,1e-9);
            CLOSE(extended[0][j],base[0][j],1e-12);
        }
        for (int j = 1; j < m; ++j)
            CHECK(hypot(extended[j][0]-extended[j-1][0],extended[j][1]-extended[j-1][1]) <= .010001/curvature);
        double length = cal_length(extended,m-1);
        min_length = fmin(min_length,length);
        max_length = fmax(max_length,length);
        free(base);
        free(extended);
    }
    printf("six_aircraft_sampled_spread=%.9g\n",max_length-min_length);
    CHECK((max_length-min_length)*curvature < 5e-5);
}

int main(int argc, char **argv)
{
    CHECK(argc >= 2);
    if (!strcmp(argv[1],"allocation")) allocation();
    else if (!strcmp(argv[1],"crossings")) crossings();
    else if (!strcmp(argv[1],"paper")) { CHECK(argc == 3); verify_paper(atof(argv[2])); }
    else { CHECK(argc == 3); verify_group(argv[2]); }
    return 0;
}
