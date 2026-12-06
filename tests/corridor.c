#include "check.h"
#include <route.h>
#include <rrt_planner.h>
#include <stdint.h>

static uint32_t state = 0xd321beefu;
static double random01(void)
{
    state = 1664525u*state+1013904223u;
    return state/4294967296.0;
}

/* Independent long-double reference. Positive clearance between a convex
   cell and a filled simple polygon requires no containment or crossings
   in either direction as well as positive boundary-to-boundary distance. */
static long double orient(const double a[], const double b[], const double p[])
{
    return ((long double)b[0]-a[0])*(p[1]-a[1])-((long double)b[1]-a[1])*(p[0]-a[0]);
}

static double point_segment(const double p[], const double a[], const double b[])
{
    long double x = b[0]-a[0], y = b[1]-a[1], u = p[0]-a[0], v = p[1]-a[1];
    long double t = x*x+y*y > 0 ? fmaxl(0,fminl(1,(u*x+v*y)/(x*x+y*y))) : 0;
    return (double)hypotl(u-t*x,v-t*y);
}

static double segment_distance(const double a[], const double b[], const double c[], const double d[])
{
    if (orient(a,b,c)*orient(a,b,d) < 0 && orient(c,d,a)*orient(c,d,b) < 0) return 0;
    return fmin(fmin(point_segment(a,c,d),point_segment(b,c,d)),
                fmin(point_segment(c,a,b),point_segment(d,a,b)));
}

static int inside(const double p[], const double v[][2], int edges)
{
    int parity = 0;
    if (v[0][0] != v[edges][0] || v[0][1] != v[edges][1]) return 0;
    for (int i = 0; i < edges; ++i) {
        const double *a = v[i], *b = v[i+1];
        if ((a[1]>p[1]) != (b[1]>p[1])) {
            long double side = orient(a,b,p);
            if ((b[1]>a[1] && side>0) || (b[1]<a[1] && side<0)) parity ^= 1;
        }
    }
    return parity;
}

static double clearance(const ObstacleSet *s, const double a[], const double b[])
{
    double best = INFINITY;
    for (int j = 0; j < s->count; ++j) {
        const double (*v)[2] = s->poly[j];
        if (inside(a,v,s->edges[j]) || inside(b,v,s->edges[j])) return 0;
        for (int i = 0; i < s->edges[j]; ++i)
            best = fmin(best,segment_distance(a,b,v[i],v[i+1]));
    }
    return best;
}

static void sample(const ObstacleSet *s, const SafePolytope *p, const double xy[], double r)
{
    const double tol = 2e-8;
    double query[][2] = {{xy[0],xy[1]},{xy[0],xy[1]}};
    CHECK(sfc_polytope_contains(p,xy,-tol));
    CHECK(clearance(s,xy,xy) >= r-tol);
    CHECK(!obstacle_set_chk_line_exp(s,query,r-tol,r-tol));
    CHECK(!chk_line_capsule_collision(query,s->poly,s->count,(int *)s->edges,r-tol));
}

static int rectangle_hit(const ObstacleSet *set, const double line[][2], double left, double right)
{
    double dx = line[1][0]-line[0][0], dy = line[1][1]-line[0][1], len = hypot(dx,dy);
    if (!len) return clearance(set,line[0],line[0]) <= fmin(left,right);
    double rectangle[5][2];
    for (int i = 0; i <= 4; ++i) {
        int j = i%4, end = j == 1 || j == 2;
        double offset = j < 2 ? -right : left;
        rectangle[i][0] = line[end][0]-dy/len*offset;
        rectangle[i][1] = line[end][1]+dx/len*offset;
    }
    for (int i = 0; i < 4; ++i)
        if (clearance(set,rectangle[i],rectangle[i+1]) == 0) return 1;
    for (int i = 0; i < set->count; ++i)
        if (inside(set->poly[i][0],rectangle,4)) return 1;
    return 0;
}

static void shapes(double v[][MAX_VERTICES][2], int edges[])
{
    const double rect[][2] = {{-3,-2},{3,-2},{3,2},{-3,2},{-3,-2}};
    const double ell[][2] = {{-4,-4},{4,-4},{4,-1},{-1,-1},{-1,4},{-4,4},{-4,-4}};
    const double open[][2] = {{-4,2},{1,-3},{1,-3},{3,2},{4,-1}};
    for (int i = 0; i < 5; ++i) {
        double x = 7+86*random01(), y = 7+86*random01();
        double angle = i ? 6*random01() : 0, size = .6+random01();
        for (int j = 0; j <= edges[i]; ++j) {
            double u, t;
            if (i == 3) {
                double r = j%2 ? 1.8 : 4.7, phase = (j%8)*M_PI/4;
                u = r*cos(phase); t = r*sin(phase);
            } else {
                const double *pt = i < 2 ? rect[j] : i == 2 ? ell[j] : open[j];
                u = pt[0]; t = pt[1];
            }
            v[i][j][0] = x+size*(u*cos(angle)-t*sin(angle));
            v[i][j][1] = y+size*(u*sin(angle)+t*cos(angle));
        }
    }
}

static void invariants(void)
{
    for (int run = 0; run < 600; ++run) {
        double v[5][MAX_VERTICES][2], seed[2][2];
        int edges[] = {4,4,6,8,4};
        shapes(v,edges);
        ObstacleSet set;
        CHECK(obstacle_set_init(&set,v,5,edges));
        double r = .05+2.5*random01();
        for (int j = 0; j < 6; ++j) {
            double query[][2] = {{100*random01(),100*random01()},{100*random01(),100*random01()}};
            if (j < 5) {
                /* Force a crossing through the middle of one edge. */
                double *a = v[j][0], *b = v[j][1];
                for (int k = 0; k < 2; ++k) query[1][k] = a[k]+b[k]-query[0][k];
            }
            int hit = clearance(&set,query[0],query[1]) <= r;
            CHECK(j == 5 || hit);
            CHECK(obstacle_set_chk_capsule(&set,query,r) == hit);
            CHECK(chk_line_capsule_collision(query,v,5,edges,r) == hit);
            CHECK(obstacle_set_chk_line_exp(&set,query,3,1) == rectangle_hit(&set,query,3,1));
        }
        do {
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 2; ++j) seed[i][j] = 100*random01();
            if (run%6 == 0) memcpy(seed[1],seed[0],sizeof(seed[0]));
            if (run%6 == 1) seed[0][0] = 0;
        } while (clearance(&set,seed[0],seed[1]) < r+1e-5);
        CHECK(!obstacle_set_chk_capsule(&set,seed,r));
        SafePolytope p;
        CHECK(sfc_inflate_segment(&set,seed[0],seed[1],0,100,0,100,r,&p));
        CHECK(p.vert_count >= 3 && p.vert_count <= SFC_MAX_PLANES && p.area > 0 && p.inscribed_r > 0);
        CLOSE(sfc_polytope_margin(&p,p.center),p.inscribed_r,1e-10);
        for (int i = 0; i < p.plane_count; ++i) CLOSE(hypot(p.a[i][0],p.a[i][1]),1,1e-12);
        for (int i = 0; i <= 16; ++i) {
            double t = i/16., xy[] = {(1-t)*seed[0][0]+t*seed[1][0],(1-t)*seed[0][1]+t*seed[1][1]};
            sample(&set,&p,xy,r);
        }
        double area = 0;
        for (int i = 0; i < p.vert_count; ++i) {
            const double *a = p.verts[i], *b = p.verts[(i+1)%p.vert_count];
            double mid[] = {(a[0]+b[0])/2,(a[1]+b[1])/2};
            sample(&set,&p,a,r);
            sample(&set,&p,mid,r);
            area += .5*(a[0]*b[1]-a[1]*b[0]);
            for (int j = 0; j < p.vert_count; ++j) CHECK(orient(a,b,p.verts[j]) >= -1e-8);
            CHECK(clearance(&set,a,b) >= r-2e-8);
            for (int j = 0; j < 8; ++j) {
                double u = random01(), t = (1-u)*random01();
                double xy[] = {u*a[0]+t*b[0]+(1-u-t)*p.center[0],
                               u*a[1]+t*b[1]+(1-u-t)*p.center[1]};
                sample(&set,&p,xy,r);
            }
        }
        CLOSE(area,p.area,1e-8);
        for (int i = 0; i < set.count; ++i)
            for (int j = 0; j <= edges[i]; ++j) CHECK(sfc_polytope_margin(&p,v[i][j]) <= -r+2e-8);
        obstacle_set_free(&set);
    }
    puts("600 seeded scenes: polygon boundary distances, containment, convexity and interior samples verified");
}

static void geometry(void)
{
    ObstacleSet empty = {0};
    SafePolytope a,b,q;
    double s[] = {1,2}, t[] = {8,5};
    CHECK(sfc_inflate_segment(&empty,s,t,0,10,0,8,0,&a));
    CLOSE(a.area,80,1e-12);
    CLOSE(a.inscribed_r,4,1e-12);
    CHECK(sfc_inflate_segment(&empty,t,t,4,14,3,7,0,&b));
    CHECK(sfc_polytope_intersect(&a,&b,-5,20,-5,20,&q));
    CLOSE(q.area,24,1e-12);
    CLOSE(q.inscribed_r,2,1e-12);
    CHECK(!sfc_polytope_intersect(&a,&b,0,4,0,3,&q));
    CHECK(!sfc_inflate_segment(&empty,s,t,2,10,0,8,0,&q));
    CHECK(!sfc_inflate_segment(&empty,s,t,0,10,0,8,NAN,&q));
    /* Translation, point seed at a corner, and intersection output aliasing. */
    double corner[] = {1e7,-1e7};
    CHECK(sfc_inflate_segment(&empty,corner,corner,1e7,1e7+10,-1e7,-1e7+4,0,&q));
    CLOSE(q.inscribed_r,2,1e-9);
    CLOSE(q.area,40,1e-9);
    CHECK(sfc_polytope_intersect(&q,&q,1e7,1e7+10,-1e7,-1e7+4,&q));
    CHECK(sfc_polytope_contains(&q,corner,0));

    /* Inside the re-entrant bay is free, while a seed in either solid arm is invalid. */
    double v[][MAX_VERTICES][2] = {{{0,0},{8,0},{8,2},{2,2},{2,8},{0,8},{0,0}}};
    int edges[] = {6};
    ObstacleSet set;
    CHECK(obstacle_set_init(&set,v,1,edges));
    double p[] = {3,3}, end[] = {5,6};
    CHECK(sfc_inflate_segment(&set,p,end,-10,10,-10,10,.8,&q));
    CHECK(sfc_polytope_contains(&q,p,0));
    CHECK(!sfc_polytope_contains(&q,(double[]){1,5},0));
    CHECK(!sfc_inflate_segment(&set,(double[]){1,5},end,-10,10,-10,10,0,&q));
    CHECK(!sfc_inflate_segment(&set,p,(double[]){2.3,7},-10,10,-10,10,.8,&q));
    obstacle_set_free(&set);

    /* The initial whitened normal to this point obstacle would shave the
       seed endpoint after subtracting radius one. Euclidean separation fits. */
    double tip[][MAX_VERTICES][2] = {{{10.9,.8},{10.9,.8}}};
    int one[] = {1};
    CHECK(obstacle_set_init(&set,tip,1,one));
    double start[] = {0,0}, finish[] = {10,0};
    CHECK(sfc_inflate_segment(&set,start,finish,-2,15,-5,5,1,&q));
    CHECK(sfc_polytope_contains(&q,start,0) && sfc_polytope_contains(&q,finish,0));
    CHECK(sfc_polytope_margin(&q,tip[0][0]) <= -1+1e-12);
    CHECK(sfc_inflate_segment(&set,finish,start,-2,15,-5,5,1,&b));
    CLOSE(q.area,b.area,1e-9);
    obstacle_set_free(&set);
}

static double length(const double w[][2], int n)
{
    double l = 0;
    for (int i = 1; i < n; ++i) l += hypot(w[i][0]-w[i-1][0],w[i][1]-w[i-1][1]);
    return l;
}

static void optimize(void)
{
    int edges[] = {4};
    double poly[1][MAX_VERTICES][2], w[][2] = {{0,0},{10,8},{20,0}};
    gen_rec_obs(poly[0],4,4,(double[]){10,0});
    ObstacleSet set;
    CHECK(obstacle_set_init(&set,poly,1,edges));
    SafeCorridor c = {0};
    CHECK(sfc_build_corridor(&set,w,3,-3,23,-10,15,1,&c) && c.count == 2);
    SafePolytope q;
    CHECK(sfc_polytope_intersect(c.polytopes,c.polytopes+1,-3,23,-10,15,&q));
    double before = length(w,3);
    double limit = 1.4;
    CHECK(sfc_optimize_waypoints(&c,&set,w,3,.4,.4,.5,limit) == 3);
    CHECK(sfc_polytope_contains(&q,w[1],-1e-10));
    CHECK(length(w,3) < before-.1);
    double turn = fabs(pi2pi(atan2(-w[1][1],20-w[1][0])-atan2(w[1][1],w[1][0])));
    CHECK(turn <= limit && turn < 2*atan2(8,10));
    CHECK(!obstacle_set_chk_line_exp(&set,w,.4,.4) && !obstacle_set_chk_line_exp(&set,w+1,.4,.4));
    obstacle_set_free(&set);
    ObstacleSet empty = {0};
    double merged[][2] = {{0,0},{3,1},{6,0},{8,2},{10,0}};
    CHECK(sfc_build_corridor(&empty,merged,5,0,10,-2,4,0,&c) && c.count == 1 && c.end_waypoint[0] == 4);
    CHECK(sfc_optimize_waypoints(&c,&empty,merged,5,0,0,1,M_PI) == 2);
    CHECK(merged[0][0] == 0 && merged[1][0] == 10 && merged[1][1] == 0);

    /* Review regression: obtuse-angle shortcut forbidden by turn limit must not
       collapse w[2] onto w[1] and break prepare_route_corridor. */
    double pin[1][MAX_VERTICES][2];
    gen_rec_obs(pin[0],0.2,0.2,(double[]){10.2,-0.2});
    CHECK(obstacle_set_init(&set,pin,1,edges));
    double obtuse[][2] = {{10,-5},{10,0},{12,0},{9,-2}};
    CHECK(sfc_build_corridor(&set,obtuse,4,0,20,-10,10,0,&c));
    int om = sfc_optimize_waypoints(&c,&set,obtuse,4,0,0,0,2.6);
    CHECK(om >= 2);
    for (int i = 1; i < om; ++i)
        CHECK(hypot(obtuse[i][0]-obtuse[i-1][0],obtuse[i][1]-obtuse[i-1][1]) > 1e-4);
    Route r = {0};
    CHECK(prepare_route_corridor(&r,obtuse,om,M_PI/2,-M_PI/2,&set,&c,0,0));
    CHECK(!prepare_route_corridor(&r,obtuse,om,M_PI/2,-M_PI/2,&set,&c,INFINITY,0));
    free(r.sections);
    obstacle_set_free(&set);
    sfc_free_corridor(&c);
}

static void passage(void)
{
    double v[2][MAX_VERTICES][2];
    gen_rec_obs(v[0],20,40,(double[]){50,26.5});
    gen_rec_obs(v[1],20,40,(double[]){50,73.5});
    int edges[] = {4,4};
    ObstacleSet set;
    CHECK(obstacle_set_init(&set,v,2,edges));
    double w[][2] = {{14,53},{45,50},{84,46}};
    CHECK(obstacle_set_chk_line_exp(&set,w,10,2));
    CHECK(!obstacle_set_chk_line_exp(&set,w,3,1) && !obstacle_set_chk_line_exp(&set,w+1,3,1));
    SafeCorridor c = {0};
    CHECK(sfc_build_corridor(&set,w,3,0,100,0,100,1,&c));
    Route route = {0};
    FILE *f = fopen("sfc-bend.txt","w");
    CHECK(f && fputs("14 53\n45 50\n84 46\n",f) >= 0 && !fclose(f));
    CHECK(!prepare_route(&route,"sfc-bend.txt",0,0,v,2,edges,3,1));
    CHECK(prepare_route_corridor(&route,w,3,0,0,&set,&c,3,1));
    DubinsPlan *saved = route.sections;
    CHECK(!prepare_route_corridor(&route,w,3,0,0,&set,&c,10,10));
    CHECK(route.sections == saved && route.count == 2);
    for (int i = 0; i < route.count; ++i) {
        const DubinsPlan *p = &route.sections[i];
        CHECK(!obstacle_set_chk_segments(&set,p->shortest.mode,p->shortest.length,3,p->curvature,p->start,3,1));
        if (i) CLOSE(pi2pi(p->start[2]-route.sections[i-1].goal[2]),0,1e-12);
    }
    /* A blocked direct chord and walls extending beyond the search box
       force the sampled tree through the seven-unit gate. */
    double blocked[][2] = {{0,42},{100,42}};
    CHECK(obstacle_set_chk_line_exp(&set,blocked,3,1));
    for (int seed = 0; seed < 20; ++seed) {
        srand(2026+seed);
        Point forward[MAX_NODES];
        double points[MAX_NODES][2];
        int n = rrt_search_points((Node){0,42,NULL,0},(Node){100,42,NULL,0},&set,
                                  3,1,forward,15,0,100,35,65,1.4,1);
        CHECK(n >= 3);
        for (int i = 0; i < n; ++i) { points[i][0] = forward[i].x; points[i][1] = forward[i].y; }
        CHECK(sfc_build_corridor(&set,points,n,0,100,35,65,1,&c));
        int m = sfc_optimize_waypoints(&c,&set,points,n,3,1,3,1.4);
        CHECK(m >= 3 && prepare_route_corridor(&route,points,m,0,0,&set,&c,3,1));
        for (int i = 0; i < route.count; ++i) {
            DubinsPlan *p = &route.sections[i];
            CHECK(!obstacle_set_chk_segments(&set,p->shortest.mode,p->shortest.length,3,p->curvature,p->start,3,1));
        }
    }
    free(route.sections);
    sfc_free_corridor(&c);
    obstacle_set_free(&set);
}

static void equivalence(void)
{
    int edges[] = {4};
    double poly[1][MAX_VERTICES][2];
    gen_rec_obs(poly[0],6,10,(double[]){20,20});
    ObstacleSet set;
    CHECK(obstacle_set_init(&set,poly,1,edges));
    Node start = {0,20,NULL,0}, goal = {40,20,NULL,0};
    for (int seed = 1; seed <= 20; ++seed) {
        Point w[MAX_NODES];
        srand(seed);
        int n = rrt_search_points(start,goal,&set,1,1,w,5,0,40,0,40,1.5,1);
        srand(seed);
        CHECK(rrt_star_geo(start,goal,poly,1,edges,1,1,"sfc-tree.txt",5,0,40,0,40,1.5));
        double (*rows)[3] = NULL;
        CHECK(n >= 3 && read_points("sfc-tree.txt",2,&rows) == n);
        for (int i = 0; i < n; ++i)
            CHECK(w[i].x == rows[n-1-i][0] && w[i].y == rows[n-1-i][1]);
        free(rows);
    }
    obstacle_set_free(&set);
}

static void format(const char *filename, int expected)
{
    FILE *f = fopen(filename,"r");
    char line[256], extra;
    double a,b,c;
    int n = 0;
    CHECK(f);
    while (fgets(line,sizeof(line),f)) {
        int fields = expected == 2 ? sscanf(line,"%lf %lf %c",&a,&b,&extra)
                                   : sscanf(line,"%lf %lf %lf %c",&a,&b,&c,&extra);
        CHECK(fields == expected && isfinite(a) && isfinite(b));
        if (expected == 3) CHECK(isfinite(c));
        ++n;
    }
    CHECK(n >= 2 && !ferror(f) && fclose(f) == 0);
}

static void outputs(void)
{
    const char *prefix[] = {"output","output_reverse","output_rrt_dubins","rrt_elongation"};
    for (int i = 0; i < 3; ++i) {
        char names[4][48];
        for (int k = 0; k < 4; ++k) {
            snprintf(names[k],sizeof(names[k]),"%s%d.txt",prefix[k],i);
            format(names[k],k < 2 ? 2 : 3);
        }
        double (*raw)[3], (*forward)[3];
        int n = read_points(names[0],2,&raw);
        CHECK(n >= 2 && read_points(names[1],2,&forward) == n);
        for (int k = 0; k < n; ++k)
            CHECK(raw[n-k-1][0] == forward[k][0] && raw[n-k-1][1] == forward[k][1]);
        CHECK(forward[0][0] == 0 && forward[0][1] == 50*i);
        CHECK(forward[n-1][0] == 100 && forward[n-1][1] == 20+30*i);
        free(raw);
        free(forward);
    }
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!strcmp(argv[1],"invariants")) invariants();
    else if (!strcmp(argv[1],"geometry")) geometry();
    else if (!strcmp(argv[1],"optimize")) optimize();
    else if (!strcmp(argv[1],"passage")) passage();
    else if (!strcmp(argv[1],"equivalence")) equivalence();
    else if (!strcmp(argv[1],"outputs")) outputs();
    else return 1;
    return 0;
}

