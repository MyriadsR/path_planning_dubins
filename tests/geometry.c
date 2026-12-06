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


void geometry_differential(void);

static void boundaries(void)
{
    int n[] = {1};
    double line[][2] = {{0,0},{4,0}}, point[][2] = {{0,0},{0,0}};
    double p[1][MAX_VERTICES][2] = {{{-1,2},{1,2}}};
    CHECK(chk_LR_line_exp_collision(point,p,1,n,10,2));
    CHECK(chk_line_exp_collision(point,p,1,n,2));
    CHECK(!chk_LR_line_exp_collision(point,p,1,n,0,10));
    p[0][0][1] = p[0][1][1] = 2.00001;
    CHECK(!chk_LR_line_exp_collision(point,p,1,n,10,2));
    CHECK(!chk_LR_line_exp_collision(point,p,1,n,2,10));
    CHECK(!chk_LR_line_exp_collision(point,p,1,n,1e16,2));
    for (int end = 0; end < 2; ++end) {
        double x = end ? 7 : -3;
        p[0][0][0] = p[0][1][0] = x;
        p[0][0][1] = 4;
        p[0][1][1] = 8;
        ObstacleSet set;
        CHECK(obstacle_set_init(&set,p,1,n));
        CHECK(!obstacle_set_chk_line_exp(&set,line,5,5));
        CHECK(obstacle_set_chk_capsule(&set,line,5));
        CHECK(!obstacle_set_chk_capsule(&set,line,5-1e-8));
        CHECK(chk_line_capsule_collision(line,p,1,n,5));
        obstacle_set_free(&set);
    }
    n[0] = 4;
    box(p[0],2,0,20);
    double lc, rc;
    chk_line_side_clearances(line,p,1,n,10,&lc,&rc);
    CHECK(lc == 0 && rc == 0 && chk_line_capsule_collision(point,p,1,n,0));
    n[0] = 1;
    double diagonal[1][MAX_VERTICES][2] = {{{-2,-3},{6,5}}};
    chk_line_side_clearances(line,diagonal,1,n,10,&lc,&rc);
    CHECK(lc == 0 && rc == 0);
    diagonal[0][0][1] = 1;
    diagonal[0][1][1] = 9;
    chk_line_side_clearances(line,diagonal,1,n,10,&lc,&rc);
    CHECK(lc == 3 && rc == 10);
    chk_line_side_clearances(line,diagonal,1,n,1e16,&lc,&rc);
    CHECK(lc == 3 && rc == 1e16);
    double contact[1][MAX_VERTICES][2] = {{{-3,-15},{14,70}}};
    chk_line_side_clearances(line,contact,1,n,100,&lc,&rc);
    CHECK(lc == 0 && rc == 0 && judge_elong_dir(line,contact,1,n,100) == ELON_L);
    double tangent[1][MAX_VERTICES][2] = {{{-2,3},{6,3}}};
    CHECK(chk_LR_line_exp_collision(line,tangent,1,n,3,0));
    CHECK(!chk_LR_line_exp_collision(line,tangent,1,n,3-1e-8,0));
    for (int i = 0; i < 4; ++i) {
        static const int axis[][2] = {{1,0},{0,1},{-1,0},{0,-1}};
        Arc a = {0,0,2,i*M_PI/2-.13,0,.3};
        for (int j = 0; j < 2; ++j) {
            p[0][j][0] = 3*axis[i][0]-(2*j-1)*axis[i][1];
            p[0][j][1] = 3*axis[i][1]+(2*j-1)*axis[i][0];
        }
        ObstacleSet set;
        CHECK(obstacle_set_init(&set,p,1,n));
        CHECK(obstacle_set_chk_arc(&set,a,1,0));
        CHECK(!obstacle_set_chk_arc(&set,a,1-1e-8,0));
        CHECK(chk_arc_poly_collision(a,p,1,n,1,0));
        obstacle_set_free(&set);
    }
    /* Open chain with only the trailing endpoint inside the annulus. */
    double radial[1][MAX_VERTICES][2] = {{{0,0},{1.9,1.9}}};
    Arc a = {0,0,2,.7,.85,.15};
    CHECK(chk_arc_poly_collision(a,radial,1,n,1,.2));
    double long_line[][2] = {{0,0},{1e14,0}};
    double parallel[1][MAX_VERTICES][2] = {{{1,.1},{3,.1}}};
    CHECK(!chk_line_capsule_collision(long_line,parallel,1,n,.05));
    CHECK(!chk_LR_line_exp_collision(long_line,parallel,1,n,.05,1));
    chk_line_side_clearances(long_line,parallel,1,n,1,&lc,&rc);
    CHECK(lc == .1 && rc == 1);
    ObstacleSet empty;
    CHECK(obstacle_set_init(&empty,NULL,0,NULL));
    obstacle_set_side_clearances(&empty,line,7,&lc,&rc);
    CHECK(lc == 7 && rc == 7 && obstacle_set_judge_elong_dir(&empty,line,7) == ELON_L);
    obstacle_set_free(&empty);
    n[0] = MAX_VERTICES;
    CHECK(!obstacle_set_init(&empty,p,1,n));
    CHECK(obstacle_set_chk_line_exp(&empty,line,1,1));
    obstacle_set_free(&empty);

    /* Review regression checks:
       1) Rotated capsule with radius >> L and endpoint at exact distance radius.
       2) Rotated OBB far corner at s = L with left >> L.
       3) Cached vs uncached boundary agreement when left/radius >> L.
       4) s = 0 cap consistency between OBB and side clearances.
       5) Invalid arc guard in chk_arc_angle_overlap. */
    n[0] = 1;
    for (int k = 1; k <= 15; ++k) {
        double ang = 0.21 * k;
        double ux = cos(ang), uy = sin(ang);
        double rot[][2] = {{0,0},{ux,uy}};
        double cap_r = 1000.0;
        for (int end = 0; end < 2; ++end) {
            double sign = end ? 1.0 : -1.0;
            double bx = end ? ux : 0.0, by = end ? uy : 0.0;
            double e[1][MAX_VERTICES][2] = {{{bx + sign*cap_r*ux, by + sign*cap_r*uy},
                                             {bx + sign*(cap_r+1.0)*ux, by + sign*(cap_r+1.0)*uy}}};
            ObstacleSet set;
            CHECK(obstacle_set_init(&set,e,1,n));
            CHECK(chk_line_capsule_collision(rot,e,1,n,cap_r));
            CHECK(obstacle_set_chk_capsule(&set,rot,cap_r));
            obstacle_set_free(&set);
        }
        double corner[1][MAX_VERTICES][2] = {{{ux - cap_r*uy, uy + cap_r*ux},
                                              {2.0*ux - cap_r*uy, 2.0*uy + cap_r*ux}}};
        ObstacleSet set;
        CHECK(obstacle_set_init(&set,corner,1,n));
        CHECK(chk_LR_line_exp_collision(rot,corner,1,n,cap_r,0));
        CHECK(obstacle_set_chk_line_exp(&set,rot,cap_r,0));
        obstacle_set_free(&set);
    }
    {
        double unit[][2] = {{0,0},{1,0}};
        double y_edge = 1000.0 + 12.0 * DBL_EPSILON * 1000.0;
        double edge[1][MAX_VERTICES][2] = {{{0.2, y_edge},{0.8, y_edge}}};
        ObstacleSet set;
        CHECK(obstacle_set_init(&set,edge,1,n));
        CHECK(chk_LR_line_exp_collision(unit,edge,1,n,1000.0,0) ==
              obstacle_set_chk_line_exp(&set,unit,1000.0,0));
        CHECK(chk_line_capsule_collision(unit,edge,1,n,1000.0) ==
              obstacle_set_chk_capsule(&set,unit,1000.0));
        obstacle_set_free(&set);
    }
    {
        double cap0[1][MAX_VERTICES][2] = {{{-1e-15, 1.0},{-1e-15, 2.0}}};
        CHECK(chk_LR_line_exp_collision(line,cap0,1,n,2.0,0));
        chk_line_side_clearances(line,cap0,1,n,10.0,&lc,&rc);
        CLOSE(lc,1.0,1e-12);
        CLOSE(rc,10.0,1e-12);
    }
    {
        Arc neg_r = {0,0,-1,0,1,1}, nan_r = {0,0,NAN,0,1,1};
        double seg[][2] = {{10,10},{11,10}};
        CHECK(chk_arc_angle_overlap(seg,1,neg_r));
        CHECK(chk_arc_angle_overlap(seg,1,nan_r));
    }
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!strcmp(argv[1],"line")) lines();
    else if (!strcmp(argv[1],"arc")) arcs();
    else if (!strcmp(argv[1],"boundaries")) boundaries();
    else if (!strcmp(argv[1],"differential")) geometry_differential();
    else obstacles();
    return 0;
}
