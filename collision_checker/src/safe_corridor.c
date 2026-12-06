#include <safe_corridor.h>
#include "geometry_internal.h"
#include <stdint.h>

typedef struct { double x, y; } Vec;
typedef struct { Vec normal; double b; } Plane;
typedef struct { Vec p; int incoming; } Vertex;
typedef struct { Vec center, axis; double major, minor; } Ellipse;

static Vec point(const double p[2]) { return (Vec){p[0],p[1]}; }
static Vec add(Vec a, Vec b) { return (Vec){a.x+b.x,a.y+b.y}; }
static Vec sub(Vec a, Vec b) { return (Vec){a.x-b.x,a.y-b.y}; }
static Vec scale(Vec a, double k) { return (Vec){a.x*k,a.y*k}; }
static Vec perp(Vec a) { return (Vec){-a.y,a.x}; }
static double dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y; }
static double cross(Vec a, Vec b) { return a.x*b.y-a.y*b.x; }
static double norm(Vec a) { return hypot(a.x,a.y); }
static void put(double p[2], Vec v) { p[0]=v.x; p[1]=v.y; }

static int valid_box(double xa, double xb, double ya, double yb)
{
    return xa < xb && ya < yb && isfinite(xb-xa) && isfinite(yb-ya);
}

static int valid_h(const SafePolytope *p)
{
    return p && p->plane_count >= 3 && p->plane_count <= SFC_MAX_PLANES;
}

double sfc_polytope_margin(const SafePolytope *poly, const double p[2])
{
    if (!valid_h(poly) || !p || !isfinite(p[0]) || !isfinite(p[1])) return -INFINITY;
    double margin = INFINITY;
    for (int i = 0; i < poly->plane_count; ++i)
        margin = fmin(margin,poly->b[i]-dot(point(poly->a[i]),point(p)));
    return margin;
}

int sfc_polytope_contains(const SafePolytope *poly, const double p[2], double margin)
{
    return isfinite(margin) && sfc_polytope_margin(poly,p) >= margin;
}

/* At a vertex of the (x,y,r) clearance LP three support planes are
   tight. Use the actual minimum slack to certify each candidate radius. */
static void chebyshev(SafePolytope *p)
{
    p->inscribed_r = sfc_polytope_margin(p,p->center);
    for (int i = 0; i < p->plane_count; ++i) {
        for (int j = i+1; j < p->plane_count; ++j) {
            Vec u = sub(point(p->a[j]),point(p->a[i]));
            double d = p->b[j]-p->b[i];
            for (int k = j+1; k < p->plane_count; ++k) {
                Vec v = sub(point(p->a[k]),point(p->a[i]));
                double e = p->b[k]-p->b[i], det = cross(u,v);
                if (det == 0) continue;
                double c[] = {(d*v.y-e*u.y)/det,(u.x*e-v.x*d)/det};
                if (p->b[i]-dot(point(p->a[i]),point(c)) <= p->inscribed_r) continue;
                double r = sfc_polytope_margin(p,c);
                if (r > p->inscribed_r) {
                    memcpy(p->center,c,sizeof(c));
                    p->inscribed_r = r;
                }
            }
        }
    }
}

enum { CLIP_CAP = 2*SFC_MAX_PLANES+8 };

static void box_planes(Plane *h, double xa, double xb, double ya, double yb)
{
    h[0]=(Plane){{-1,0},-xa}; h[1]=(Plane){{0,-1},-ya};
    h[2]=(Plane){{1,0},xb};   h[3]=(Plane){{0,1},yb};
}

/* Keep the supporting plane of each incoming edge during clipping.
   This eliminates redundant constraints without fitting lines to rounded vertices. */
static int clip(const Plane *h, int nh, double xa, double xb, double ya, double yb, SafePolytope *out)
{
    Vertex vertices[CLIP_CAP] = {{{xa,ya},0},{{xb,ya},1},{{xb,yb},2},{{xa,yb},3}};
    Vertex next[CLIP_CAP];
    int n = 4;
    for (int k = 4; k < nh; ++k) {
        int m = 0;
        for (int i = 0; i < n; ++i) {
            Vertex a = vertices[(i+n-1)%n], b = vertices[i];
            double da = dot(h[k].normal,a.p)-h[k].b, db = dot(h[k].normal,b.p)-h[k].b;
            if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                Vec x = add(a.p,scale(sub(b.p,a.p),da/(da-db)));
                if (m >= CLIP_CAP) return 0;
                next[m++] = (Vertex){x,da > 0 ? k : b.incoming};
            }
            if (db <= 0) {
                if (m >= CLIP_CAP) return 0;
                if (db == 0 && da > 0) b.incoming = k;
                next[m++] = b;
            }
        }
        if (m < 3) return 0;
        memcpy(vertices,next,(size_t)m*sizeof(*next));
        n = m;
    }
    SafePolytope p = {0};
    Vec mean = {0,0}, origin = vertices[0].p;
    for (int i = 0; i < n; ++i) {
        Vec a = vertices[(i+n-1)%n].p, b = vertices[i].p;
        if (a.x == b.x && a.y == b.y) continue;
        int j = p.vert_count;
        if (j >= SFC_MAX_PLANES) return 0;
        put(p.verts[j],b);
        Plane edge = h[vertices[i].incoming];
        put(p.a[j],edge.normal);
        p.b[j] = edge.b;
        ++p.vert_count;
        p.area += 0.5*cross(sub(a,origin),sub(b,origin));
        mean = add(mean,sub(b,origin));
    }
    if (!(p.area > 0) || !isfinite(p.area) || p.vert_count < 3) return 0;
    p.plane_count = p.vert_count;
    put(p.center,add(origin,scale(mean,1.0/p.vert_count)));
    chebyshev(&p);
    if (!(p.inscribed_r > 0)) return 0;
    *out = p;
    return 1;
}

int sfc_polytope_intersect(const SafePolytope *a, const SafePolytope *b,
    double xa, double xb, double ya, double yb, SafePolytope *out)
{
    if (!out || !valid_h(a) || !valid_h(b) || !valid_box(xa,xb,ya,yb)) return 0;
    Plane h[CLIP_CAP];
    box_planes(h,xa,xb,ya,yb);
    int n = 4;
    const SafePolytope *inputs[] = {a,b};
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < inputs[j]->plane_count; ++i)
            h[n++] = (Plane){point(inputs[j]->a[i]),inputs[j]->b[i]};
    return clip(h,n,xa,xb,ya,yb,out);
}

typedef struct {
    const double (*v)[2];
    int edges, active;
    Plane plane;
    double distance;
} Primitive;

static double support(const Primitive *o, Vec a)
{
    double value = dot(a,point(o->v[0]));
    for (int i = 1; i <= o->edges; ++i) value = fmin(value,dot(a,point(o->v[i])));
    return value;
}

static Vec whiten(const Ellipse *e, Vec p)
{
    Vec d = sub(p,e->center);
    return (Vec){dot(e->axis,d)/e->major,dot(perp(e->axis),d)/e->minor};
}

static Vec nearest(Vec a, Vec b, Vec p)
{
    Vec d = sub(b,a);
    double len2 = dot(d,d);
    double t = len2 ? fmin(1,fmax(0,dot(sub(p,a),d)/len2)) : 0;
    return add(a,scale(d,t));
}

/* For disjoint planar segments a closest pair includes an endpoint. */
static int separator(Primitive *o, Vec start, Vec end, const Ellipse *e, double inflation)
{
    Vec s = whiten(e,start), t = whiten(e,end), best = {0,0};
    double distance = INFINITY;
    Vec a = whiten(e,point(o->v[0]));
    for (int i = 1; i <= o->edges; ++i) {
        Vec b = whiten(e,point(o->v[i]));
        Vec gaps[] = {sub(a,nearest(s,t,a)),sub(b,nearest(s,t,b)),
                      sub(nearest(a,b,s),s),sub(nearest(a,b,t),t)};
        for (int j = 0; j < 4; ++j) {
            double d = norm(gaps[j]);
            if (d < distance) { distance = d; best = gaps[j]; }
        }
        a = b;
    }
    Vec world = add(scale(e->axis,best.x/e->major),scale(perp(e->axis),best.y/e->minor));
    o->distance = distance;
    double length = norm(world);
    if (!(length > 0) || !isfinite(length)) return 0;
    world = scale(world,1/length);
    double limit = support(o,world)-inflation;
    double seed = fmax(dot(world,start),dot(world,end));
    if (seed > limit || !isfinite(limit)) return 0;
    /* Move one ulp inward where possible, including for zero inflation. */
    o->plane = (Plane){world,fmax(seed,nextafter(limit,-INFINITY))};
    return 1;
}

static double ellipse_scale(const SafePolytope *p, Ellipse e)
{
    double ratio = INFINITY;
    for (int i = 0; i < p->plane_count; ++i) {
        Vec a = point(p->a[i]);
        double reach = hypot(e.major*dot(a,e.axis),e.minor*dot(a,perp(e.axis)));
        ratio = fmin(ratio,(p->b[i]-dot(a,e.center))/reach);
    }
    return ratio;
}

/* Principal axes of the affine disk center + [u v] * unit_disk.
   The determinant gives the small singular value without subtracting two
   nearly equal eigenvalues for a long, narrow seed. */
static Ellipse affine_disk(Vec center, Vec u, Vec v)
{
    double xx = u.x*u.x+v.x*v.x, yy = u.y*u.y+v.y*v.y, xy = u.x*u.y+v.x*v.y;
    double angle = 0.5*atan2(2*xy,xx-yy);
    double major = sqrt(0.5*(xx+yy+hypot(xx-yy,2*xy)));
    return (Ellipse){center,{cos(angle),sin(angle)},major,fabs(cross(u,v))/major};
}

/* Identify the limiting support at a seed endpoint. Distinct active
   normals form a corner, where a smooth nondegenerate disk cannot fit. */
static int contact(const SafePolytope *p, Vec seed)
{
    int side = -1;
    for (int i = 0; i < p->plane_count; ++i) {
        Vec a = point(p->a[i]);
        double tol = 16*DBL_EPSILON*(1+fabs(p->b[i])+fabs(a.x*seed.x)+fabs(a.y*seed.y));
        if (p->b[i]-dot(a,seed) > tol) continue;
        if (side >= 0 && fabs(cross(a,point(p->a[side]))) > 1e-12) return -2;
        side = i;
    }
    return side;
}

static int fits_seed(const SafePolytope *p, Ellipse e, Vec s, Vec t)
{
    const double tol = 128*DBL_EPSILON;
    return e.minor > 0 && isfinite(e.major) && ellipse_scale(p,e) >= 1-tol &&
           norm(whiten(&e,s)) <= 1+tol && norm(whiten(&e,t)) <= 1+tol;
}

static Ellipse seed_ellipse(const SafePolytope *p, Vec s, Vec t, Ellipse interior)
{
    int i = contact(p,s), j = contact(p,t);
    if (i == -2 || j == -2) return interior;
    Vec u = scale(sub(t,s),0.5), mid = add(s,u);
    double half = norm(u);
    if (half == 0) {
        double xy[] = {s.x,s.y}, r = sfc_polytope_margin(p,xy);
        if (i < 0 && r > 0) return (Ellipse){s,{1,0},r,r};
        if (i >= 0) {
            /* Tangent disk at a single workspace/obstacle face. */
            Vec a = point(p->a[i]);
            r = p->inscribed_r;
            for (int k = 0; k < p->plane_count; ++k) {
                Vec b = point(p->a[k]);
                double slope = 1-dot(a,b);
                if (k != i && slope > 0) r = fmin(r,(p->b[k]-dot(b,s))/slope);
            }
            Ellipse disk = {sub(s,scale(a,r)),{1,0},r,r};
            if (fits_seed(p,disk,s,t)) return disk;
        }
        return interior;
    }
    if (i >= 0 && i == j) return interior; /* Two contacts on one flat face. */
    Vec a = i >= 0 ? point(p->a[i]) : scale(u,-1/half);
    Vec b = j >= 0 ? point(p->a[j]) : scale(u,1/half);
    if (i >= 0 && j >= 0 && fabs(cross(a,b)) > 1e-10) {
        /* In the wedge formed by two tangent lines, use coordinates with
           those lines as axes and contacts (1,0), (0,1). The ellipse
           (x+y-1)^2 = k*x*y touches both for every 0 < k < 4. */
        double det = cross(a,b);
        Vec sum_axis = scale(sub(scale(perp(a),dot(b,sub(mid,t))),
                                 scale(perp(b),dot(a,sub(mid,s)))),1/det);
        for (double d = 1; d > DBL_EPSILON; d *= .25) {
            Ellipse candidate = affine_disk(add(mid,scale(sum_axis,d)),scale(u,sqrt(1+d)),
                                            scale(sum_axis,sqrt(d*(1+d))));
            if (fits_seed(p,candidate,s,t)) return candidate;
        }
        return interior;
    }
    /* With at most one independent contact normal, keep the seed as a
       diameter of an affine disk. Its second column follows the tangent,
       which need not be orthogonal to the seed in world coordinates. */
    Vec tangent = perp(j >= 0 ? b : a);
    double width = INFINITY;
    for (int k = 0; k < p->plane_count; ++k) {
        Vec normal = point(p->a[k]);
        double slack = p->b[k]-dot(normal,mid), axial = fabs(dot(normal,u));
        double side = fabs(dot(normal,tangent));
        if (side > 0 && k != i && k != j)
            width = fmin(width,sqrt(fmax(0,(slack-axial)*(slack+axial)))/side);
    }
    if (width > 0 && isfinite(width)) {
        Ellipse candidate = affine_disk(mid,u,scale(tangent,width*(1-32*DBL_EPSILON)));
        if (fits_seed(p,candidate,s,t)) return candidate;
    }
    return interior;
}

static Ellipse update_ellipse(const SafePolytope *p, Vec s, Vec t)
{
    Vec mean = {0,0};
    for (int i = 0; i < p->vert_count; ++i) mean = add(mean,point(p->verts[i]));
    mean = scale(mean,1.0/p->vert_count);
    double xx=0, xy=0, yy=0;
    for (int i = 0; i < p->vert_count; ++i) {
        Vec d = sub(point(p->verts[i]),mean);
        xx += d.x*d.x; xy += d.x*d.y; yy += d.y*d.y;
    }
    double angle = 0.5*atan2(2*xy,xx-yy);
    double trace = xx+yy, spread = hypot(xx-yy,2*xy);
    Ellipse e = {mean,{cos(angle),sin(angle)},sqrt((trace+spread)/2),
                 sqrt(fmax((trace-spread)/2,DBL_EPSILON*trace))};
    double factor = ellipse_scale(p,e)*(1-16*DBL_EPSILON);
    e.major *= factor; e.minor *= factor;
    if (norm(whiten(&e,s)) <= 1 && norm(whiten(&e,t)) <= 1) return e;

    /* Seed support is enforced separately even for corner contacts, where
       an inscribed nondegenerate ellipse cannot contain the seed. */
    Ellipse fit = seed_ellipse(p,s,t,e);
    double shrink = fmin(1,ellipse_scale(p,fit));
    fit.major *= shrink;
    fit.minor *= shrink;
    return fit;
}

static int within_roundoff(Plane h, Vec v)
{
    double tol = 32*DBL_EPSILON*(1+fabs(h.b)+fabs(h.normal.x*v.x)+fabs(h.normal.y*v.y));
    return dot(h.normal,v)-h.b <= tol;
}

int sfc_inflate_segment(const ObstacleSet *set, const double p0[2], const double p1[2],
    double xa, double xb, double ya, double yb, double inflation, SafePolytope *out)
{
    if (!valid_set(set) || !p0 || !p1 || !out || !valid_box(xa,xb,ya,yb) ||
        !(inflation >= 0) || !isfinite(inflation)) return 0;
    double line[][2] = {{p0[0],p0[1]},{p1[0],p1[1]}};
    for (int i = 0; i < 2; ++i)
        if (!(line[i][0]>=xa && line[i][0]<=xb && line[i][1]>=ya && line[i][1]<=yb)) return 0;
    if (obstacle_set_chk_capsule(set,line,inflation)) return 0;
    if ((size_t)set->count > SIZE_MAX/(MAX_VERTICES*sizeof(Primitive))) return 0;
    Primitive *obs = calloc((size_t)set->count*MAX_VERTICES,sizeof(*obs));
    if (set->count && !obs) return 0;
    size_t n = 0;
    for (int i = 0; i < set->count; ++i) {
        int edges = set->edges[i];
        int whole = set->cache && set->cache[i].rectangle;
        for (int j = 0; j < edges; j += whole ? edges : 1)
            obs[n++] = (Primitive){.v=set->poly[i]+j,.edges=whole ? edges : 1};
    }
    Vec s = point(p0), t = point(p1);
    double len = norm(sub(t,s)), eps = 1e-4*fmax(1,len);
    Ellipse e = {scale(add(s,t),0.5),len ? scale(sub(t,s),1/len) : (Vec){1,0},len/2+eps,eps};
    const Ellipse euclidean = {s,{1,0},1,1};
    SafePolytope best = {0};
    for (int round = 0; round < 4; ++round) {
        Plane h[SFC_MAX_PLANES];
        int nh = 4, valid = 1;
        box_planes(h,xa,xb,ya,yb);
        for (size_t i = 0; i < n; ++i) {
            obs[i].active = 1;
            for (int j = 0; j < 4; ++j) {
                if (support(&obs[i],h[j].normal)-inflation >= h[j].b) {
                    obs[i].active = 0;
                    break;
                }
            }
            if (!obs[i].active) continue;
            if (!separator(&obs[i],s,t,&e,inflation)) {
                double metric_distance = obs[i].distance;
                if (!separator(&obs[i],s,t,&euclidean,inflation)) { valid = 0; break; }
                obs[i].distance = metric_distance;
            }
        }
        while (valid) {
            size_t k = n;
            for (size_t i = 0; i < n; ++i)
                if (obs[i].active && (k == n || obs[i].distance < obs[k].distance)) k = i;
            if (k == n) break;
            if (nh == SFC_MAX_PLANES) { valid = 0; break; }
            Plane cut = obs[k].plane;
            h[nh++] = cut;
            obs[k].active = 0;
            for (size_t i = 0; i < n; ++i)
                if (obs[i].active && support(&obs[i],cut.normal)-inflation >= cut.b)
                    obs[i].active = 0;
        }
        SafePolytope cell;
        if (!valid || !clip(h,nh,xa,xb,ya,yb,&cell)) break;
        /* Check the H/V conversion against every original separator,
           including constraints removed as redundant during clipping. */
        for (int j = 0; valid && j < nh; ++j) {
            valid = within_roundoff(h[j],s) && within_roundoff(h[j],t);
            for (int k = 0; valid && k < cell.vert_count; ++k)
                valid = within_roundoff(h[j],point(cell.verts[k]));
        }
        if (!valid) break;
        if (cell.area > best.area) best = cell;
        if (!n) break;
        e = update_ellipse(&cell,s,t);
    }
    free(obs);
    if (!best.vert_count) return 0;
    *out = best;
    return 1;
}

void sfc_free_corridor(SafeCorridor *c)
{
    if (c) {
        free(c->polytopes);
        free(c->end_waypoint);
        *c = (SafeCorridor){0};
    }
}

int sfc_build_corridor(const ObstacleSet *set, const double w[][2], int n,
    double xa, double xb, double ya, double yb, double inflation, SafeCorridor *out)
{
    if (!out || !w || n < 2) return 0;
    SafeCorridor c = {.capacity=n-1,.xa=xa,.xb=xb,.ya=ya,.yb=yb};
    c.polytopes = calloc((size_t)n-1,sizeof(*c.polytopes));
    c.end_waypoint = calloc((size_t)n-1,sizeof(*c.end_waypoint));
    if (!c.polytopes || !c.end_waypoint) goto fail;
    for (int i = 1; i < n; ++i) {
        if (c.count == 0 || !sfc_polytope_contains(&c.polytopes[c.count-1],w[i],0)) {
            if (!sfc_inflate_segment(set,w[i-1],w[i],xa,xb,ya,yb,inflation,&c.polytopes[c.count])) goto fail;
            ++c.count;
            /* A new cell may also cover the entire preceding run. Keep
               the original segment indices valid when removing that cell. */
            while (c.count >= 2) {
                int first = c.count > 2 ? c.end_waypoint[c.count-3] : 0;
                int covered = 1;
                for (int j = first; covered && j < i; ++j)
                    covered = sfc_polytope_contains(&c.polytopes[c.count-1],w[j],0);
                if (!covered) break;
                c.polytopes[c.count-2] = c.polytopes[c.count-1];
                --c.count;
            }
        }
        c.end_waypoint[c.count-1] = i;
    }
    sfc_free_corridor(out);
    *out = c;
    return 1;
fail:
    sfc_free_corridor(&c);
    return 0;
}

static int clear(const ObstacleSet *set, Vec a, Vec b, double left, double right)
{
    double line[][2] = {{a.x,a.y},{b.x,b.y}};
    return !obstacle_set_chk_line_exp(set,line,left,right);
}

static int turn_ok(Vec a, Vec b, Vec c, double limit)
{
    Vec u = sub(b,a), v = sub(c,b);
    if (!(dot(u,u) > 0 && dot(v,v) > 0)) return 0;
    if (limit >= M_PI) return 1;
    return fabs(atan2(cross(u,v),dot(u,v))) <= limit;
}

static int feasible_move(const ObstacleSet *set, const double w[][2], int n, int k,
                         Vec v, double left, double right, double angle)
{
    Vec a = point(w[k-1]), b = point(w[k+1]);
    return norm(sub(v,a)) > 1e-4 && norm(sub(b,v)) > 1e-4 &&
           turn_ok(a,v,b,angle) && (k < 2 || turn_ok(point(w[k-2]),a,v,angle)) &&
           (k+2 >= n || turn_ok(v,b,point(w[k+2]),angle)) &&
           clear(set,a,v,left,right) && clear(set,v,b,left,right);
}

static double local_cost(Vec a, Vec x, Vec b, const SafePolytope *q, double margin)
{
    double xy[] = {x.x,x.y};
    double deficit = fmax(0,margin-sfc_polytope_margin(q,xy));
    return norm(sub(x,a))+norm(sub(x,b)) + deficit*deficit/fmax(margin,1e-6);
}

/* Shorten a proposed step to its first supporting plane. The subsequent
   backtracking checks both adjacent edges and all three affected turns. */
static Vec project_step(const SafePolytope *q, Vec start, Vec step)
{
    double t = 1;
    for (int i = 0; i < q->plane_count; ++i) {
        Vec a = point(q->a[i]);
        double speed = dot(a,step);
        if (speed > 0) t = fmin(t,(q->b[i]-dot(a,start))/speed);
    }
    return scale(step,fmax(0,t < 1 ? t*(1-16*DBL_EPSILON) : t));
}

int sfc_optimize_waypoints(const SafeCorridor *c, const ObstacleSet *set, double w[][2],
    int n, double left, double right, double margin, double angle)
{
    if (!c || !valid_set(set) || !w || n < 2 || !c->polytopes || c->count < 1 ||
        !(margin >= 0 && angle >= 0 && left >= 0 && right >= 0) ||
        !isfinite(margin+angle+left+right)) return 0;
    if (c->end_waypoint ? c->end_waypoint[c->count-1] != n-1 : c->count != n-1) return 0;
    SafePolytope *overlap = calloc((size_t)n,sizeof(*overlap));
    if (!overlap) return 0;
    int cell = 0;
    for (int i = 1; i < n; ++i) {
        const SafePolytope *p = &c->polytopes[cell];
        if (!sfc_polytope_contains(p,w[i-1],-1e-9) || !sfc_polytope_contains(p,w[i],-1e-9) ||
            !clear(set,point(w[i-1]),point(w[i]),left,right) ||
            (i >= 2 && !turn_ok(point(w[i-2]),point(w[i-1]),point(w[i]),angle))) {
            free(overlap);
            return 0;
        }
        if (i == n-1) break;
        if (i == (c->end_waypoint ? c->end_waypoint[cell] : cell+1)) {
            if (++cell >= c->count) { free(overlap); return 0; }
            /* An overlap can be a point or a line. Freeze this waypoint. */
            sfc_polytope_intersect(p,&c->polytopes[cell],c->xa,c->xb,c->ya,c->yb,&overlap[i]);
        } else overlap[i] = *p;
    }
    for (int pass = 0; pass < 8; ++pass) {
        int moved = 0;
        for (int k = 1; k < n-1; ++k) {
            const SafePolytope *q = &overlap[k];
            if (!q->vert_count) continue;
            Vec a = point(w[k-1]), b = point(w[k+1]), x = point(w[k]);
            Vec straight = nearest(a,b,x), center = point(q->center);
            double desired = fmin(margin,q->inscribed_r);
            double weight = desired > 0 ? fmax(0,1-sfc_polytope_margin(q,w[k])/desired) : 0;
            Vec targets[] = {add(scale(straight,1-weight),scale(center,weight)),straight,center};
            double best = local_cost(a,x,b,q,desired);
            for (int j = 0; j < 3; ++j) {
                Vec step = project_step(q,x,sub(targets[j],x));
                for (int back = 0; back < 12; ++back, step = scale(step,0.5)) {
                    Vec v = add(x,step);
                    double cost = local_cost(a,v,b,q,desired), xy[] = {v.x,v.y};
                    if (cost+1e-10 < best && sfc_polytope_contains(q,xy,0) &&
                        feasible_move(set,w,n,k,v,left,right,angle)) {
                        put(w[k],v);
                        best = cost;
                        moved = 1;
                        break;
                    }
                }
            }
        }
        if (!moved) break;
    }
    free(overlap);
    for (int k = 1; k < n-1;) {
        int covered = 0;
        for (int j = 0; j < c->count && !covered; ++j)
            covered = sfc_polytope_contains(&c->polytopes[j],w[k-1],0) &&
                      sfc_polytope_contains(&c->polytopes[j],w[k+1],0);
        Vec a = point(w[k-1]), b = point(w[k+1]);
        if (covered && clear(set,a,b,left,right) &&
            (k < 2 || turn_ok(point(w[k-2]),a,b,angle)) &&
            (k+2 >= n || turn_ok(a,b,point(w[k+2]),angle))) {
            memmove(w+k,w+k+1,(size_t)(n-k-1)*sizeof(*w));
            --n;
            if (k > 1) --k;
        } else ++k;
    }
    return n;
}


