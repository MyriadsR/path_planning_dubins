#include "check.h"
#include <collaboration.h>

static void integrate(int mode, double length, double k, double pose[])
{
    CHECK(isfinite(length) && length >= 0);
    if (mode == DUBINS_S) {
        pose[0] += length*cos(pose[2])/k;
        pose[1] += length*sin(pose[2])/k;
    } else {
        int sign = mode == DUBINS_L ? 1 : -1;
        double angle = pose[2]+sign*length;
        pose[0] += sign*(sin(angle)-sin(pose[2]))/k;
        pose[1] -= sign*(cos(angle)-cos(pose[2]))/k;
        pose[2] = angle;
    }
}

static void modes(void)
{
    void (*solvers[])(double,double,double,int[],double[]) =
        {LSL_GET,RSR_GET,LSR_GET,RSL_GET,LRL_GET,RLR_GET,LRL_GET2,RLR_GET2};
    for (int i = 0; i < 8; ++i) {
        int m[3], count = 0;
        double l[3];
        for (int j = 1; j <= 30; ++j) {
            double a = j*.17, b = j*.37, d = .2*j;
            solvers[i](a,b,d,m,l);
            if (l[0] < 0) continue;
            double pose[] = {0,0,a};
            for (int s = 0; s < 3; ++s) integrate(m[s],l[s],1,pose);
            CHECK(hypot(pose[0]-d,pose[1]) < 2e-12 && fabs(pi2pi(pose[2]-b)) < 2e-12);
            ++count;
        }
        CHECK(count > 0);
    }
}

static void interpolation(void)
{
    int m[] = {DUBINS_S};
    double l[] = {2}, x[7] = {0}, y[7] = {0}, yaw[7] = {0};
    x[5] = 78;
    CHECK(InterpPath(x,y,yaw,m,1,l,.5,2,4) == 0 && x[1] == 0);
    CHECK(InterpPath(x,y,yaw,m,1,l,.5,2,5) == 5);
    CHECK(x[4] == 1 && x[5] == 78);
    CHECK(InterpPath(x,y,yaw,m,1,l,1e-300,2,7) == 0);
    CHECK(InterpPath(x,y,yaw,m,1,l,0,2,7) == 0);
    double start[] = {1,0,0}, end[] = {30,0,0};
    for (int i = 0; i < 2; ++i) {
        remove("straight.txt");
        double k = i ? 3 : .001;
        CLOSE(PathGen(start,end,k,.01,"straight.txt"),29*k,1e-11);
        double (*rows)[3];
        int n = read_points("straight.txt",3,&rows);
        CHECK(n >= 1+(int)floor(29*k/.01));
        CLOSE(rows[n-1][0],end[0],1e-10);
        for (int j = 1; j < n; ++j) CHECK(rows[j][0] >= rows[j-1][0] && rows[j][1] == 0);
        free(rows);
    }
    {
        double a[] = {0,0,0}, b[] = {0,0,M_PI}, (*wide)[3];
        remove("large_radius.txt");
        CHECK(PathGen(a,b,1e-6,.01,"large_radius.txt") < DBL_MAX);
        int count = read_points("large_radius.txt",3,&wide);
        CHECK(count > 100 && count < 1000);
        CHECK(hypot(wide[count-1][0],wide[count-1][1]) < 1e-8);
        free(wide);
    }
    remove("cross_axis.txt");
    double below[] = {1,-3,M_PI/2}, above[] = {1,3,M_PI/2};
    CLOSE(PathGen(below,above,2,.5,"cross_axis.txt"),12,1e-12);
    double (*crossing)[3];
    int samples = read_points("cross_axis.txt",3,&crossing);
    CHECK(samples == 25 && fabs(crossing[12][1]) < 1e-12 && fabs(crossing[24][1]-3) < 1e-12);
    free(crossing);
    start[2] = 2.1;
    remove("single.txt");
    CHECK(PathGen(start,start,1,.1,"single.txt") == 0);
    double (*rows)[3];
    CHECK(read_points("single.txt",3,&rows) == 1);
    CLOSE(rows[0][2],2.1,1e-12);
    free(rows);
    CHECK(PathGen(start,end,1,.1,"missing_directory/path.txt") == DBL_MAX);
    CHECK(PathGen(start,end,0,.1,NULL) == DBL_MAX);
    CHECK(!Dubins_Elongation_Dir(start,end,1,.1,.1,"bad.txt",10));
    end[0] = NAN;
    CHECK(PathGen(start,end,1,.1,"bad.txt") == DBL_MAX);
}

static void growth(int type)
{
    double starts[][3] = {{2,3,M_PI/6},{-4.5537,-1.3816,2.65},{1.535,-.2869,5.7537},
        {2,3,M_PI/6},{0,0,-M_PI/6},{1.6253,-3.9714,3.96},{-4.4641,1.4021,.5136}};
    double goals[][3] = {{5,6,-M_PI/4},{-sqrt(3),-2,0},{0,-1,0},{8,8,0},
        {3.5,0,M_PI/6},{-sqrt(3),-2,0},{-sqrt(3),0,0}};
    double k = type == CCC ? .05 : 1;
    /* Translation exposes a second world-frame transform in clearance evaluation. */
    double *s = starts[type], *g = goals[type];
    s[0] += 72; s[1] -= 33; g[0] += 72; g[1] -= 33;
    DubinsPlan p;
    CHECK(dubins_plan(s,g,k,&p) && p.type == type);
    double max_pos = 0, max_len = 0, max_angle = 0;
    double extras[] = {.001,.03,2*M_PI+.3,10};
    for (int i = 0; i < 4; ++i) {
        for (int dir = 0; dir < 2; ++dir) {
            DubinsSegments path;
            double l = extras[i];
            CHECK(dubins_extend(&p,l,dir,&path));
            double end[] = {s[0],s[1],s[2]};
            for (int seg = 0; seg < path.count; ++seg) integrate(path.mode[seg],path.length[seg],k,end);
            max_pos = fmax(max_pos,hypot(end[0]-g[0],end[1]-g[1]));
            max_angle = fmax(max_angle,fabs(pi2pi(end[2]-g[2])));
            max_len = fmax(max_len,fabs(sum(path.length,path.count)-p.cost-l));
        }
    }
    CHECK(max_pos < 2e-10 && max_len < 2e-10 && max_angle < 2e-12);
    double limit = .03/k;
    CLOSE(tolerance_elongation(type,s,g,k,.01,NULL,0,NULL,1,1,limit,.007/k),limit,1e-14);
    CHECK(tolerance_elongation(INVALID,s,g,k,.01,NULL,0,NULL,1,1,limit,1) == 0);
    double poly[1][MAX_VERTICES][2];
    int n[] = {4};
    for (int last = 0; last <= 1; ++last) {
        double center[] = {last ? g[0] : s[0],last ? g[1] : s[1]};
        gen_rec_obs(poly[0],.005,.005,center);
        CHECK(tolerance_elongation(type,s,g,k,.01,poly,1,n,0,0,limit,.01/k) == 0);
    }
    if (type == O4 || type == O5) {
        DubinsSegments candidate;
        CHECK(dubins_extend(&p,.3,ELON_L,&candidate));
        double center[3] = {s[0],s[1],s[2]};
        integrate(candidate.mode[0],candidate.length[0]/2,k,center);
        gen_rec_obs(poly[0],1e-4,1e-4,center);
        CHECK(!chk_dubins_collision(p.shortest.mode,p.shortest.length,k,s,poly,1,n,0,0));
        CHECK(tolerance_elongation(type,s,g,k,.01,poly,1,n,0,0,.3/k,.3/k) == 0);
    }
    char name[40];
    snprintf(name,sizeof(name),"growth%d.txt",type);
    remove(name);
    CHECK(Dubins_Elongation(s,g,k,.002,.03,name));
    double (*rows)[3];
    int count = read_points(name,3,&rows);
    CHECK(count > 1);
    CHECK(hypot(rows[count-1][0]-g[0],rows[count-1][1]-g[1]) < 1e-9);
    CLOSE(k*cal_length(rows,count-1),p.cost+.03,3e-6);
    free(rows);
    printf("type=%d position_error=%.3g heading_error=%.3g normalized_length_error=%.3g\n",
        type,max_pos,max_angle,max_len);
}

static void limits(void)
{
    double s[] = {0,0,0}, g[] = {4,0,0};
    DubinsPlan p;
    DubinsSegments path;
    CHECK(dubins_plan(s,g,1,&p) && p.type == O3);
    for (int j = -1; j <= 1; ++j) {
        double extra = 2*M_PI-4+j*.001;
        CHECK(dubins_extend(&p,extra,ELON_L,&path));
        double end[3] = {0};
        for (int i = 0; i < path.count; ++i) integrate(path.mode[i],path.length[i],1,end);
        CLOSE(end[0],4,1e-10);
        CLOSE(sum(path.length,path.count),4+extra,1e-10);
    }
    g[0] = 8;
    CHECK(dubins_plan(s,g,1,&p));
    double poly[1][MAX_VERTICES][2];
    double center[] = {4,1.5};
    int n[] = {4};
    gen_rec_obs(poly[0],.3,.3,center);
    double safe = tolerance_elongation_dir(O3,s,g,1,.01,poly,1,n,0,0,3,.1,ELON_L);
    CHECK(safe > 0 && safe < 3);
    CHECK(dubins_extend(&p,safe,ELON_L,&path));
    CHECK(!chk_segments_collision(path.mode,path.length,path.count,1,s,poly,1,n,0,0));
    CHECK(dubins_extend(&p,safe+.1,ELON_L,&path));
    CHECK(chk_segments_collision(path.mode,path.length,path.count,1,s,poly,1,n,0,0));
    CLOSE(tolerance_elongation_dir(O3,s,g,1,.01,poly,1,n,0,0,3,.1,ELON_R),3,0);
    g[0] = 0;
    CHECK(dubins_plan(s,g,1,&p));
    CHECK(!dubins_extend(&p,1,ELON_L,&path));
    CHECK(dubins_extend(&p,2*M_PI+.5,ELON_L,&path));
    double end[3] = {0};
    for (int i = 0; i < path.count; ++i) integrate(path.mode[i],path.length[i],1,end);
    CHECK(hypot(end[0],end[1]) < 1e-12);
    CLOSE(sum(path.length,path.count),2*M_PI+.5,1e-12);
}

/* Sweep a deterministic grid of positions/headings and both O6 intervals.
   Integrate independently of NewPoseGet and the sample writer. */
static void sweep_cases(void)
{
    int cases[7] = {0};
    double max_position = 0, max_length = 0;
    for (int a = 0; a < 13; ++a) {
        for (int b = 0; b < 13; ++b) {
            for (int d = 1; d <= 12; ++d) {
                double s[] = {0,0,(a+.23)*2*M_PI/13};
                double g[] = {.45*d,0,(b+.31)*2*M_PI/13};
                DubinsPlan p;
                CHECK(dubins_plan(s,g,1,&p));
                double extras[] = {.002,.4,1.7,4.3,6.2,7.1};
                double max_short = DBL_MAX, min_long = 0;
                if (p.type == O6) {
                    int m[3];
                    double l[3];
                    LRL_GET2(p.alpha,p.beta,p.distance,m,l);
                    max_short = l[0] >= 0 ? sum(l,3) : -1;
                    RLR_GET2(p.alpha,p.beta,p.distance,m,l);
                    if (l[0] >= 0) max_short = fmax(max_short,sum(l,3));
                    min_long = min_curv(s,g,m,l,1);
                }
                for (int j = 0; j < 6; ++j) {
                    DubinsSegments path;
                    double target = p.cost+extras[j];
                    int feasible = target <= max_short || target >= min_long;
                    CHECK(dubins_extend(&p,extras[j],ELON_L,&path) == feasible);
                    if (!feasible) continue;
                    double end[] = {s[0],s[1],s[2]};
                    for (int k = 0; k < path.count; ++k) integrate(path.mode[k],path.length[k],1,end);
                    max_position = fmax(max_position,hypot(end[0]-g[0],end[1]-g[1]));
                    max_length = fmax(max_length,fabs(sum(path.length,path.count)-target));
                    CHECK(fabs(pi2pi(end[2]-g[2])) < 1e-10);
                    ++cases[p.type];
                }
            }
        }
    }
    for (int i = 0; i < 7; ++i) CHECK(cases[i] > 0);
    CHECK(max_position < 1e-9 && max_length < 1e-9);
    printf("grid_configurations=%d requests=%d position_error=%.3g length_error=%.3g\n",
        13*13*12,13*13*12*6,max_position,max_length);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!strcmp(argv[1],"modes")) modes();
    else if (!strcmp(argv[1],"interpolation")) interpolation();
    else if (!strcmp(argv[1],"grid")) sweep_cases();
    else if (!strcmp(argv[1],"limits")) limits();
    else growth(atoi(argv[1]));
    return 0;
}
