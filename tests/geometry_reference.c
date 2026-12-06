/* World-space reference predicates. These do not call collision_checker.
   Use long double so the clearance bisection is independent of the query frame. */
#include "check.h"
#include <chk_collision.h>
#include <stdint.h>

typedef struct { long double x,y; } Vec;
static Vec sub(Vec a, Vec b) { return (Vec){a.x-b.x,a.y-b.y}; }
static Vec add(Vec a, Vec b, long double t) { return (Vec){a.x+t*b.x,a.y+t*b.y}; }
static long double cross(Vec a, Vec b) { return a.x*b.y-a.y*b.x; }
static long double dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y; }
static Vec vec(const double a[]) { return (Vec){a[0],a[1]}; }

static int on(Vec p, Vec a, Vec b)
{
    return cross(sub(p,a),sub(b,a)) == 0 && dot(sub(p,a),sub(p,b)) <= 0;
}

static int cuts(Vec a, Vec b, Vec c, Vec d)
{
    long double u = cross(sub(b,a),sub(c,a)), v = cross(sub(b,a),sub(d,a));
    long double s = cross(sub(d,c),sub(a,c)), t = cross(sub(d,c),sub(b,c));
    return (u*v < 0 && s*t < 0) || on(a,c,d) || on(b,c,d) || on(c,a,b) || on(d,a,b);
}

static int inside(Vec p, const Vec v[], int n)
{
    if (n < 3 || v[0].x != v[n].x || v[0].y != v[n].y) return 0;
    int winding = 0;
    for (int i = 0; i < n; ++i) {
        Vec a = v[i], b = v[i+1];
        long double side = cross(sub(b,a),sub(p,a));
        winding += a.y <= p.y && b.y > p.y && side > 0;
        winding -= a.y > p.y && b.y <= p.y && side < 0;
    }
    return winding != 0;
}

static int obb(Vec a, Vec b, const Vec p[], int n, long double left, long double right)
{
    Vec d = sub(b,a);
    long double len = hypotl(d.x,d.y);
    Vec normal = {-d.y/len,d.x/len};
    Vec box[] = {add(a,normal,left),add(b,normal,left),add(b,normal,-right),add(a,normal,-right),add(a,normal,left)};
    for (int j = 0; j < n; ++j)
        for (int k = 0; k < 4; ++k)
            if (cuts(p[j],p[j+1],box[k],box[k+1])) return 1;
    return inside(p[0],box,4) || inside(a,p,n);
}

static double bisect(Vec a, Vec b, const Vec p[], int n, double limit, int left)
{
    if (obb(a,b,p,n,0,0)) return 0;
    if (!obb(a,b,p,n,left ? limit : 0,left ? 0 : limit)) return limit;
    long double lo = 0, hi = limit;
    for (int i = 0; i < 62; ++i) {
        long double mid = (lo+hi)/2;
        if (obb(a,b,p,n,left ? mid : 0,left ? 0 : mid)) hi = mid;
        else lo = mid;
    }
    return (double)hi;
}

static long double point_dist(Vec p, Vec a, Vec b)
{
    Vec d = sub(b,a);
    long double len2 = dot(d,d);
    Vec nearest = add(a,d,len2 ? fmaxl(0,fminl(1,dot(sub(p,a),d)/len2)) : 0);
    return hypotl(nearest.x-p.x,nearest.y-p.y);
}

static int capsule(Vec a, Vec b, const Vec p[], int n, double r)
{
    if (inside(a,p,n)) return 1;
    for (int i = 0; i < n; ++i) {
        Vec c = p[i], d = p[i+1];
        if (cuts(a,b,c,d) || point_dist(c,a,b) <= r || point_dist(d,a,b) <= r ||
            point_dist(a,c,d) <= r || point_dist(b,c,d) <= r) return 1;
    }
    return 0;
}

static int sector_angle(Vec v, long double start, long double span)
{
    long double period = 2*acosl(-1);
    long double delta = fmodl(atan2l(v.y,v.x)-start,period);
    if (delta < 0) delta += period;
    return (!v.x && !v.y) || delta <= span+1e-14L || period-delta < 1e-14L;
}

static int sector(Arc arc, const Vec p[], int n, double out, double in)
{
    Vec center = {arc.x,arc.y};
    long double radii[] = {fmax(0,arc.radius-in),arc.radius+out};
    long double start = arc.init_angle, span = arc.sweep_angle;
    if (!span) {
        span = arc.end_angle-start;
        if (span < 0) span += 2*M_PI;
    }
    for (int k = 0; k < 2; ++k) {
        long double angle = start+k*span;
        Vec u = {cosl(angle),sinl(angle)};
        Vec a = add(center,u,radii[0]), b = add(center,u,radii[1]);
        if (inside(a,p,n)) return 1;
        for (int j = 0; j < n; ++j)
            if (cuts(a,b,p[j],p[j+1])) return 1;
    }
    for (int j = 0; j <= n; ++j) {
        Vec a = sub(p[j],center);
        long double r = hypotl(a.x,a.y);
        if (r >= radii[0] && r <= radii[1] && sector_angle(a,start,span)) return 1;
        if (j == n) break;
        Vec d = sub(p[j+1],p[j]);
        long double A = dot(d,d), B = 2*dot(a,d);
        for (int k = 0; A && k < 2; ++k) {
            long double C = dot(a,a)-radii[k]*radii[k], disc = B*B-4*A*C;
            if (disc < 0) continue;
            for (int sign = -1; sign <= 1; sign += 2) {
                long double t = (-B+sign*sqrtl(disc))/(2*A);
                if (t >= 0 && t <= 1 && sector_angle(add(a,d,t),start,span)) return 1;
            }
        }
    }
    return 0;
}

static uint32_t state = 0xf041;
static double uniform(double low, double high)
{
    state = state*1664525u+1013904223u;
    return low+(high-low)*(state/4294967296.0);
}

void geometry_differential(void)
{
    int hits[3] = {0};
    double max_error = 0;
    for (int i = 0; i < 2400; ++i) {
        double p[2][MAX_VERTICES][2];
        int edges[2];
        double line[2][2] = {{uniform(-8,8),uniform(-8,8)},{uniform(-8,8),uniform(-8,8)}};
        double left = uniform(0,4), right = uniform(0,4), limit = 10;
        Arc arc = {uniform(-5,5),uniform(-5,5),uniform(.1,6),uniform(0,2*M_PI),0,uniform(.02,2*M_PI)};
        arc.end_angle = fmod(arc.init_angle+arc.sweep_angle,2*M_PI);
        if (i%7 == 0) arc.sweep_angle = 2*M_PI;
        else if (i%3 == 0) arc.sweep_angle = 0;
        Vec a = vec(line[0]), b = vec(line[1]);
        int rect = 0, round = 0, arc_hit = 0, path_hit = 0;
        int sign = i%2 ? 1 : -1;
        double yaw = atan2((double)(b.y-a.y),(double)(b.x-a.x));
        double pose[] = {line[0][0],line[0][1],yaw}, radius = 2.5, turn = .95;
        double lengths[] = {(double)hypotl(b.x-a.x,b.y-a.y)/radius,turn};
        int modes[] = {DUBINS_S,sign > 0 ? DUBINS_L : DUBINS_R};
        double az = yaw-sign*M_PI/2;
        Arc bend = {line[1][0]-sign*radius*sin(yaw),line[1][1]+sign*radius*cos(yaw),
                    radius,sign > 0 ? az : az-turn,0,turn};
        double left_ref = limit, right_ref = limit;
        for (int k = 0; k < 2; ++k) {
            double x = uniform(-7,7), y = uniform(-7,7), angle = uniform(0,6);
            int type = (k+i)%4, n = type == 0 ? 4 : type == 1 ? 8 : type == 2 ? 3 : 1;
            edges[k] = n;
            if (!type) {
                double center[] = {x,y};
                gen_rec_obs(p[k],uniform(.1,5),uniform(.1,5),center);
            } else {
                for (int j = 0; j < n; ++j) {
                    double r = type == 1 && j%2 ? .45 : uniform(1.8,3);
                    p[k][j][0] = x+r*cos(angle+2*M_PI*j/n);
                    p[k][j][1] = y+r*sin(angle+2*M_PI*j/n);
                }
                memcpy(p[k][n],p[k][0],sizeof(p[k][0]));
                if (n == 1) { p[k][1][0] = x+1; p[k][1][1] = y+3; }
            }
            Vec v[MAX_VERTICES];
            for (int j = 0; j <= n; ++j) v[j] = vec(p[k][j]);
            rect |= obb(a,b,v,n,left,right);
            round |= capsule(a,b,v,n,left);
            path_hit |= sector(bend,v,n,sign > 0 ? right : left,sign > 0 ? left : right);
            arc_hit |= sector(arc,v,n,left,right);
            left_ref = fmin(left_ref,bisect(a,b,v,n,limit,1));
            right_ref = fmin(right_ref,bisect(a,b,v,n,limit,0));
        }
        ObstacleSet set;
        CHECK(obstacle_set_init(&set,p,2,edges));
        CHECK(chk_LR_line_exp_collision(line,p,2,edges,left,right) == rect);
        CHECK(obstacle_set_chk_line_exp(&set,line,left,right) == rect);
        CHECK(chk_line_capsule_collision(line,p,2,edges,left) == round);
        CHECK(obstacle_set_chk_capsule(&set,line,left) == round);
        CHECK(chk_arc_poly_collision(arc,p,2,edges,left,right) == arc_hit);
        CHECK(obstacle_set_chk_arc(&set,arc,left,right) == arc_hit);
        path_hit |= rect;
        CHECK(chk_segments_collision(modes,lengths,2,1/radius,pose,p,2,edges,left,right) == path_hit);
        CHECK(obstacle_set_chk_segments(&set,modes,lengths,2,1/radius,pose,left,right) == path_hit);
        int dir = left_ref >= right_ref ? ELON_L : ELON_R;
        CHECK(judge_elong_dir(line,p,2,edges,limit) == dir);
        CHECK(obstacle_set_judge_elong_dir(&set,line,limit) == dir);
        double lc, rc, lc_cached, rc_cached;
        chk_line_side_clearances(line,p,2,edges,limit,&lc,&rc);
        obstacle_set_side_clearances(&set,line,limit,&lc_cached,&rc_cached);
        CHECK(lc == lc_cached && rc == rc_cached);
        max_error = fmax(max_error,fmax(fabs(lc-left_ref),fabs(rc-right_ref)));
        CHECK(max_error < 1e-11);
        obstacle_set_free(&set);
        hits[0] += rect;
        hits[1] += round;
        hits[2] += arc_hit;
    }
    for (int k = 0; k < 3; ++k) CHECK(hits[k] > 100 && hits[k] < 2300);
    printf("2400 scenes, 4800 polygons; hits OBB=%d capsule=%d arc=%d; max clearance error %.17g\n",
           hits[0],hits[1],hits[2],max_error);
}
