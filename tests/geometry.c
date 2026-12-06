#include "check.h"
#include <chk_collision.h>

static void box(double p[][2], double x, double y, double w)
{
    double center[] = {x,y};
    gen_rec_obs(p,w,w,center);
}

static void lines(void)
{
    double p[1][MAX_VERTICES][2], line[][2] = {{-.1,0},{.1,0}};
    box(p[0],0,0,.1);
    int n[] = {4};
    CHECK(chk_line_collision(line,p[0],4));
    double inside[][2] = {{0,0},{.01,0}};
    CHECK(chk_line_collision(inside,p[0],4));
    double collinear[][2] = {{.01,.05},{.3,.05}};
    CHECK(chk_line_collision(collinear,p[0],4));
    collinear[0][0] = .1;
    CHECK(!chk_line_collision(collinear,p[0],4));
    double horizontal[][2] = {{0,0},{5,0}};
    box(p[0],2,.25,.02);
    CHECK(chk_LR_line_exp_collision(horizontal,p,1,n,.3,0));
    CHECK(!chk_LR_line_exp_collision(horizontal,p,1,n,0,.3));
    CHECK(judge_elong_dir(horizontal,p,1,n,.3) == ELON_R);
    box(p[0],2,.305,.01);
    CHECK(chk_line_exp_collision(horizontal,p,1,n,.3));
    box(p[0],5.02,.15,.05);
    CHECK(chk_line_exp_collision(horizontal,p,1,n,.3));
    box(p[0],5.04,.15,.05);
    CHECK(!chk_line_exp_collision(horizontal,p,1,n,.3));
}

static void arcs(void)
{
    double p[1][MAX_VERTICES][2];
    int n[] = {4};
    Arc a = {0,0,2,0,1.5*M_PI,1.5*M_PI};
    box(p[0],-2.3,0,.02);
    CHECK(chk_arc_poly_collision(a,p,1,n,.4,0));
    CHECK(!chk_arc_poly_collision(a,p,1,n,0,.4));
    box(p[0],1.6,-1.6,.02);
    CHECK(!chk_arc_poly_collision(a,p,1,n,.4,.4));
    a.end_angle = 0;
    a.sweep_angle = 2*M_PI;
    box(p[0],0,-2,.01);
    CHECK(chk_arc_poly_collision(a,p,1,n,0,0));
    a.sweep_angle = 0;
    CHECK(!chk_arc_poly_collision(a,p,1,n,0,0));
    a.init_angle = 1.5*M_PI;
    a.end_angle = .5*M_PI;
    double edge[][2] = {{0,2},{1,2}};
    CHECK(chk_single_overlap(edge,a,0,2+2e-14));
    CHECK(chk_arc_angle_overlap(edge,1,a));
    a.sweep_angle = 2*M_PI;
    double horizontal[][2] = {{-3,2+1e-14},{3,2+1e-14}};
    double vertical[][2] = {{2+1e-14,-3},{2+1e-14,3}};
    CHECK(chk_arc_angle_overlap(horizontal,1,a));
    CHECK(chk_arc_angle_overlap(vertical,1,a));
    box(p[0],0,0,10);
    CHECK(chk_arc_poly_collision(a,p,1,n,.1,.1));
    box(p[0],0,0,.01);
    CHECK(!chk_arc_poly_collision(a,p,1,n,.5,.5));
    CHECK(chk_arc_poly_collision(a,p,1,n,0,3));
    double pose[] = {0,0,0}, length[] = {2*M_PI,0,0};
    for (int sign = -1; sign <= 1; sign += 2) {
        int mode[] = {sign > 0 ? DUBINS_L : DUBINS_R,DUBINS_S,DUBINS_S};
        box(p[0],0,sign*2.3,.02);
        CHECK(chk_dubins_collision(mode,length,1,pose,p,1,n,sign < 0 ? .4 : 0,sign > 0 ? .4 : 0));
        CHECK(!chk_dubins_collision(mode,length,1,pose,p,1,n,sign > 0 ? .4 : 0,sign < 0 ? .4 : 0));
        box(p[0],0,sign*1.7,.02);
        CHECK(chk_dubins_collision(mode,length,1,pose,p,1,n,sign > 0 ? .4 : 0,sign < 0 ? .4 : 0));
        CHECK(chk_dubins_collision(mode,length,0,pose,p,1,n,0,0));
    }
}

static void obstacles(void)
{
    double p[8][MAX_VERTICES][2], avoid[][2] = {{3,3},{8,8},{13,13},{5,14}};
    int bounds[] = {0,16}, sizes[] = {2,4}, invalid[] = {2,1};
    srand(7);
    for (int test = 0; test < 30; ++test) {
        CHECK(rand_gen_rec_obs_multi(p,8,3,bounds,bounds,sizes,sizes,avoid,4) == 8);
        for (int i = 0; i < 8; ++i) {
            CHECK(p[i][0][0] >= 0 && p[i][2][0] <= 16 && p[i][0][1] >= 0 && p[i][2][1] <= 16);
            for (int j = 0; j < 4; ++j) {
                double point[][2] = {{avoid[j][0],avoid[j][1]},{avoid[j][0],avoid[j][1]}};
                CHECK(!chk_line_collision(point,p[i],4));
            }
        }
    }
    CHECK(rand_gen_rec_obs_multi(p,1,0,invalid,bounds,sizes,sizes,NULL,0) == -1);
    int small[] = {0,1};
    CHECK(rand_gen_rec_obs_multi(p,8,0,small,small,sizes,sizes,NULL,0) == 0);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!strcmp(argv[1],"line")) lines();
    else if (!strcmp(argv[1],"arc")) arcs();
    else obstacles();
    return 0;
}
