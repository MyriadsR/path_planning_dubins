#include "rrt_internal.h"

int is_within_bounds(double x, double y, double xa, double xb, double ya, double yb)
{
    return x >= xa && x <= xb && y >= ya && y <= yb;
}

Node random_sample(int xa, int xb, int ya, int yb)
{
    return (Node){xa + ((double)xb-xa)*rand()/RAND_MAX, ya + ((double)yb-ya)*rand()/RAND_MAX, NULL, 0};
}

static double distance(Node a, Node b)
{
    return hypot(a.x-b.x,a.y-b.y);
}

static double point_dist(Point a, Point b)
{
    return hypot(a.x-b.x,a.y-b.y);
}

static int segment_clear(Point a, Point b, const ObstacleSet *set, double left, double right)
{
    double line[2][2] = {{a.x,a.y},{b.x,b.y}};
    return !obstacle_set_chk_line_exp(set,line,left,right);
}

static int turn_within(Point a, Point b, Point c, double angle)
{
    if (angle >= M_PI) return 1;
    double in_ang = atan2(b.y-a.y,b.x-a.x);
    double out_ang = atan2(c.y-b.y,c.x-b.x);
    return fabs(pi2pi(out_ang-in_ang)) <= angle;
}

/* Informed RRT* ellipsoidal sampling inside the prolate ellipse defined by
   foci (start, goal) and best known path cost c_best. */
static Node sample_informed(Node start, Node goal, double c_best, double c_min,
    int xa, int xb, int ya, int yb)
{
    double cx = 0.5*(start.x+goal.x), cy = 0.5*(start.y+goal.y);
    double theta = atan2(goal.y-start.y,goal.x-start.x);
    double ct = cos(theta), st = sin(theta);
    double a = 0.5*c_best;
    double b = 0.5*sqrt(fmax(0.0,c_best*c_best-c_min*c_min));
    for (int tries = 0; tries < 8; ++tries) {
        double u = (double)rand()/(double)RAND_MAX;
        double v = (double)rand()/(double)RAND_MAX;
        double r = sqrt(u), phi = 2.0*M_PI*v;
        double lx = a*r*cos(phi), ly = b*r*sin(phi);
        double x = cx + ct*lx - st*ly;
        double y = cy + st*lx + ct*ly;
        if (is_within_bounds(x,y,xa,xb,ya,yb))
            return (Node){x,y,NULL,0};
    }
    return random_sample(xa,xb,ya,yb);
}

Node *nearest_node(Node *tree, int count, Node target)
{
    Node *best = NULL;
    double minimum = DBL_MAX;
    for (int i = 0; i < count; ++i) {
        double d = distance(tree[i],target);
        if (d < minimum) {
            best = &tree[i];
            minimum = d;
        }
    }
    return best;
}

Node steer(Node *nearest, Node target, double step, double xa, double xb, double ya, double yb)
{
    double d = distance(*nearest,target);
    if (d > step && d > 0) {
        target.x = nearest->x + step/d*(target.x-nearest->x);
        target.y = nearest->y + step/d*(target.y-nearest->y);
    }
    target.x = fmin(xb,fmax(xa,target.x));
    target.y = fmin(yb,fmax(ya,target.y));
    target.parent = nearest;
    target.cost = nearest->cost + distance(*nearest,target);
    return target;
}

int get_path(Node *goal, const char *filename)
{
    if (!goal || !filename) return 0;
    FILE *file = fopen(filename,"w");
    if (!file) return 0;
    int count = 0;
    while (goal && count++ < MAX_NODES) {
        if (fprintf(file,"%.17g %.17g\n",goal->x,goal->y) < 0) break;
        goal = goal->parent;
    }
    return fclose(file) == 0 && !goal;
}

static int write_points_reversed(const Point points[], int n, const char *filename)
{
    if (!points || n < 1 || !filename) return 0;
    FILE *file = fopen(filename,"w");
    if (!file) return 0;
    int ok = 1;
    for (int i = n-1; i >= 0 && ok; --i)
        if (fprintf(file,"%.17g %.17g\n",points[i].x,points[i].y) < 0) ok = 0;
    return fclose(file) == 0 && ok;
}

/* Greedy forward line-of-sight pruning fallback for very long waypoint chains. */
static int greedy_prune(Point points[], int n, const ObstacleSet *set, double left, double right, double angle)
{
    if (n <= 2) return n;
    Point out[MAX_NODES];
    int m = 0;
    out[m++] = points[0];
    int cur = 0;
    while (cur < n-1) {
        int chosen = cur+1;
        for (int j = n-1; j > cur+1; --j) {
            if (!segment_clear(points[cur],points[j],set,left,right)) continue;
            if (m >= 2 && !turn_within(out[m-2],out[m-1],points[j],angle)) continue;
            if (j < n-1 && !turn_within(points[cur],points[j],points[j+1],angle)) continue;
            chosen = j;
            break;
        }
        out[m++] = points[chosen];
        cur = chosen;
    }
    memcpy(points,out,(size_t)m*sizeof(*points));
    return m;
}

/* Exact minimum-length subsequence DP preserving obstacle clearance and turn angle. */
static int dp_prune(Point points[], int n, const ObstacleSet *set, double left, double right, double angle)
{
    if (n <= 2) return n;
    if (n > 128) n = greedy_prune(points,n,set,left,right,angle);
    if (n <= 2 || n > 128) return n;

    size_t nn = (size_t)n*(size_t)n;
    unsigned char *clear = calloc(nn,sizeof(*clear));
    if (!clear) return n;
    for (int i = 0; i < n; ++i) {
        for (int j = i+1; j < n; ++j) {
            if (point_dist(points[i],points[j]) > 1e-10 &&
                segment_clear(points[i],points[j],set,left,right))
                clear[(size_t)i*n+j] = 1;
        }
    }

    int kept[MAX_NODES], m = 0;
    const double hop_penalty = 1e-5; /* Prefer fewer nodes when lengths tie. */

    if (angle >= M_PI) {
        double *dp = malloc((size_t)n*sizeof(*dp));
        int *prev = malloc((size_t)n*sizeof(*prev));
        if (dp && prev) {
            for (int i = 0; i < n; ++i) { dp[i] = DBL_MAX; prev[i] = -1; }
            dp[0] = 0;
            for (int j = 1; j < n; ++j) {
                for (int i = 0; i < j; ++i) {
                    if (dp[i] == DBL_MAX || !clear[(size_t)i*n+j]) continue;
                    double cand = dp[i] + point_dist(points[i],points[j]) + hop_penalty;
                    if (cand < dp[j]) { dp[j] = cand; prev[j] = i; }
                }
            }
            if (dp[n-1] < DBL_MAX) {
                for (int cur = n-1; cur >= 0; cur = prev[cur]) kept[m++] = cur;
            }
        }
        free(dp);
        free(prev);
    } else {
        double *dp = malloc(nn*sizeof(*dp));
        int *prev = malloc(nn*sizeof(*prev));
        if (dp && prev) {
            for (size_t idx = 0; idx < nn; ++idx) { dp[idx] = DBL_MAX; prev[idx] = -1; }
            for (int j = 1; j < n; ++j) {
                if (clear[j]) dp[j] = point_dist(points[0],points[j]) + hop_penalty;
            }
            for (int j = 1; j < n-1; ++j) {
                for (int i = 0; i < j; ++i) {
                    double base = dp[(size_t)i*n+j];
                    if (base == DBL_MAX) continue;
                    double in_ang = atan2(points[j].y-points[i].y,points[j].x-points[i].x);
                    for (int k = j+1; k < n; ++k) {
                        if (!clear[(size_t)j*n+k]) continue;
                        double out_ang = atan2(points[k].y-points[j].y,points[k].x-points[j].x);
                        if (fabs(pi2pi(out_ang-in_ang)) > angle) continue;
                        double cand = base + point_dist(points[j],points[k]) + hop_penalty;
                        if (cand < dp[(size_t)j*n+k]) {
                            dp[(size_t)j*n+k] = cand;
                            prev[(size_t)j*n+k] = i;
                        }
                    }
                }
            }
            int best_i = -1;
            double best_cost = DBL_MAX;
            for (int i = 0; i < n-1; ++i) {
                double c = dp[(size_t)i*n+(n-1)];
                if (c < best_cost) { best_cost = c; best_i = i; }
            }
            if (best_i >= 0) {
                int j = n-1, i = best_i;
                kept[m++] = j;
                while (i >= 0) {
                    kept[m++] = i;
                    int p = prev[(size_t)i*n+j];
                    j = i;
                    i = p;
                }
            }
        }
        free(dp);
        free(prev);
    }

    free(clear);
    if (m >= 2 && kept[m-1] == 0 && kept[0] == n-1) {
        Point out[MAX_NODES];
        for (int i = 0; i < m; ++i) out[i] = points[kept[m-1-i]];
        memcpy(points,out,(size_t)m*sizeof(*points));
        return m;
    }
    return n;
}

/* Pull remaining corner vertices toward the chord between neighbors via binary
   search so unnecessary bends flatten without violating clearance or turn limits. */
static int tighten_corners(Point points[], int n, const ObstacleSet *set, double left, double right, double xa, double xb, double ya, double yb, double angle)
{
    int moved = 0;
    for (int k = 1; k < n-1; ++k) {
        Point a = points[k-1], b = points[k], c = points[k+1];
        double dx = c.x-a.x, dy = c.y-a.y, len2 = dx*dx+dy*dy;
        if (len2 < 1e-12) continue;
        double s = ((b.x-a.x)*dx+(b.y-a.y)*dy)/len2;
        s = fmax(0.15,fmin(0.85,s));
        Point target = {a.x+s*dx,a.y+s*dy,0};
        if (point_dist(b,target) < 1e-3) continue;

        double lo = 0, hi = 1;
        Point best = b;
        int ok_any = 0;
        for (int step = 0; step < 10; ++step) {
            double mid = 0.5*(lo+hi);
            Point cand = {b.x+mid*(target.x-b.x),b.y+mid*(target.y-b.y),0};
            int ok = is_within_bounds(cand.x,cand.y,xa,xb,ya,yb) &&
                     point_dist(a,cand) > 1e-3 && point_dist(cand,c) > 1e-3 &&
                     turn_within(a,cand,c,angle) &&
                     (k < 2 || turn_within(points[k-2],a,cand,angle)) &&
                     (k+2 >= n || turn_within(cand,c,points[k+2],angle)) &&
                     segment_clear(a,cand,set,left,right) &&
                     segment_clear(cand,c,set,left,right);
            if (ok) { lo = mid; best = cand; ok_any = 1; }
            else hi = mid;
        }
        if (ok_any && lo > 1e-3) {
            points[k] = best;
            moved = 1;
        }
    }
    return moved;
}

static int prune_path(Point points[], int n, const ObstacleSet *set,
    double left, double right, double xa, double xb, double ya, double yb, double angle)
{
    if (!points || n < 1 || n > MAX_NODES || !(angle >= 0)) return 0;
    if (n <= 2) return n;
    n = dp_prune(points,n,set,left,right,angle);
    for (int pass = 0; pass < 3 && n >= 3; ++pass) {
        if (!tighten_corners(points,n,set,left,right,xa,xb,ya,yb,angle)) break;
        n = dp_prune(points,n,set,left,right,angle);
    }
    return n;
}

int rrt_prune_path(Point points[], int n, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, double xa, double xb, double ya, double yb, double angle)
{
    ObstacleSet set;
    if (!obstacle_set_init(&set,poly,count,edges)) return 0;
    int result = prune_path(points,n,&set,left,right,xa,xb,ya,yb,angle);
    obstacle_set_free(&set);
    return result;
}

static int find_best_goal_parent(Node tree[], int n, Node goal, const ObstacleSet *set, double left, double right, double angle, double *best_cost_out)
{
    int best = -1;
    double best_cost = DBL_MAX;
    for (int i = 0; i < n; ++i) {
        double d = distance(tree[i],goal);
        if (d <= 1e-10) continue;
        double total = tree[i].cost + d;
        if (total >= best_cost) continue;
        if (!chk_angle_range(&tree[i],&goal,angle)) continue;
        double line[2][2] = {{tree[i].x,tree[i].y},{goal.x,goal.y}};
        if (!obstacle_set_chk_line_exp(set,line,left,right)) {
            best = i;
            best_cost = total;
        }
    }
    if (best_cost_out) *best_cost_out = best_cost;
    return best;
}

static int build_tree(Node tree[], int capacity, Node start, Node goal, const ObstacleSet *set,
    double left, double right, double step, int xa, int xb, int ya, int yb,
    double angle, int optimize)
{
    if (!tree || capacity < 1 || capacity > MAX_NODES || !(step > 0) || !isfinite(step) || !(angle >= 0) ||
        !is_within_bounds(start.x,start.y,xa,xb,ya,yb) ||
        !is_within_bounds(goal.x,goal.y,xa,xb,ya,yb)) return 0;
    start.parent = NULL;
    start.cost = 0;
    tree[0] = start;
    int n = 1;
    double point[2][2] = {{goal.x,goal.y},{goal.x,goal.y}};
    if (obstacle_set_chk_line_exp(set,point,left,right)) return 0;
    double c_min = distance(goal,start);
    if (!c_min) return 1;

    /* Fast path: if the direct segment start -> goal is collision-free, return immediately. */
    if (capacity >= 2) {
        double direct[2][2] = {{start.x,start.y},{goal.x,goal.y}};
        if (!obstacle_set_chk_line_exp(set,direct,left,right)) {
            goal.parent = &tree[0];
            goal.cost = c_min;
            tree[1] = goal;
            return 2;
        }
    }

    int best_goal_idx = -1;
    double best_goal_cost = DBL_MAX;
    int opt_remaining = -1;

    for (int attempt = 0; n < capacity-1 && attempt < 20*MAX_NODES; ++attempt) {
        if (opt_remaining == 0) break;
        if (opt_remaining > 0) --opt_remaining;

        Node target;
        int r = rand();
        if (optimize && best_goal_idx >= 0) {
            if (r < RAND_MAX/10) target = goal;
            else if (r < (RAND_MAX/10)*9) target = sample_informed(start,goal,best_goal_cost,c_min,xa,xb,ya,yb);
            else target = random_sample(xa,xb,ya,yb);
        } else {
            target = r < (RAND_MAX/20)*3 ? goal : random_sample(xa,xb,ya,yb);
        }

        Node *nearest = nearest_node(tree,n,target);
        Node next = steer(nearest,target,step,xa,xb,ya,yb);

        /* Never insert goal as an internal tree node; try direct connection instead. */
        if (distance(next,goal) < 1e-9) {
            Node goal_cand = goal;
            goal_cand.parent = nearest;
            Node *parent = optimize
                ? nearest_angle_set(tree,n,goal_cand,angle,set,left,right)
                : nearest;
            if (!parent) continue;
            if (!optimize) {
                double line[2][2] = {{parent->x,parent->y},{goal.x,goal.y}};
                if (!chk_angle_range(parent,&goal,angle) ||
                    obstacle_set_chk_line_exp(set,line,left,right)) continue;
            }
            double total = parent->cost + distance(*parent,goal);
            if (total < best_goal_cost) {
                best_goal_idx = (int)(parent-tree);
                best_goal_cost = total;
                if (!optimize) break;
                if (opt_remaining < 0) opt_remaining = 160;
                if (best_goal_cost <= c_min + 1e-6) break;
            }
            continue;
        }

        int duplicate = 0;
        for (int i = 0; i < n && !duplicate; ++i)
            duplicate = fabs(next.x-tree[i].x) < 1e-9 && fabs(next.y-tree[i].y) < 1e-9;
        if (duplicate) continue;

        if (optimize) {
            next.parent = nearest_angle_set(tree,n,next,angle,set,left,right);
            if (!next.parent) continue;
        } else {
            double line[2][2] = {{nearest->x,nearest->y},{next.x,next.y}};
            if (!chk_angle_range(nearest,&next,angle) ||
                obstacle_set_chk_line_exp(set,line,left,right)) continue;
        }
        next.cost = next.parent->cost + distance(*next.parent,next);
        tree[n++] = next;
        Node *added = &tree[n-1];

        if (optimize) {
            rewire_angle_set(tree,n,added,set,left,right,angle);
            if (best_goal_idx >= 0) {
                if (chk_angle_range(&tree[best_goal_idx],&goal,angle))
                    best_goal_cost = tree[best_goal_idx].cost + distance(tree[best_goal_idx],goal);
                else
                    best_goal_idx = find_best_goal_parent(tree,n,goal,set,left,right,angle,&best_goal_cost);
            }
        }

        /* Direct line-of-sight goal connection check (eliminates unnecessary final hops). */
        double last = distance(*added,goal);
        if (last > 1e-10 && added->cost + last < best_goal_cost && chk_angle_range(added,&goal,angle)) {
            double line[2][2] = {{added->x,added->y},{goal.x,goal.y}};
            if (!obstacle_set_chk_line_exp(set,line,left,right)) {
                best_goal_idx = n-1;
                best_goal_cost = added->cost + last;
                if (!optimize) break;
                if (opt_remaining < 0) opt_remaining = 160;
                if (best_goal_cost <= c_min + 1e-6) break;
            }
        }
    }

    if (optimize) {
        double final_cost = DBL_MAX;
        int final_idx = find_best_goal_parent(tree,n,goal,set,left,right,angle,&final_cost);
        if (final_idx >= 0) {
            best_goal_idx = final_idx;
            best_goal_cost = final_cost;
        }
    }

    if (best_goal_idx < 0) return 0;
    goal.parent = &tree[best_goal_idx];
    goal.cost = best_goal_cost;
    tree[n] = goal;
    Node *root = &tree[n];
    for (int i = 0; root->parent && i < n; ++i) root = root->parent;
    return root == tree ? n+1 : 0;
}

int rrt_build_tree(Node tree[], int capacity, Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, double step, int xa, int xb, int ya, int yb,
    double angle, int optimize)
{
    ObstacleSet set;
    if (!obstacle_set_init(&set,poly,count,edges)) return 0;
    int result = build_tree(tree,capacity,start,goal,&set,left,right,step,xa,xb,ya,yb,angle,optimize);
    obstacle_set_free(&set);
    return result;
}

int rrt_search_points(Node start, Node goal, const ObstacleSet *set,
    double left, double right, Point forward[MAX_NODES], double step,
    int xa, int xb, int ya, int yb, double angle, int optimize)
{
    if (!set || !forward) return 0;
    Node tree[MAX_NODES];
    int n = build_tree(tree,MAX_NODES,start,goal,set,left,right,step,
                           xa,xb,ya,yb,angle,optimize);
    if (n <= 0) return 0;
    int m = 0;
    for (Node *cur = &tree[n-1]; cur; cur = cur->parent) ++m;
    int i = m;
    for (Node *cur = &tree[n-1]; cur; cur = cur->parent)
        forward[--i] = (Point){cur->x,cur->y,0};
    return prune_path(forward,m,set,left,right,xa,xb,ya,yb,angle);
}

int rrt_search(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, const char *filename, double step, int xa, int xb, int ya, int yb,
    double angle, int optimize)
{
    ObstacleSet set;
    if (!obstacle_set_init(&set,poly,count,edges)) return 0;
    Point forward[MAX_NODES];
    int m = rrt_search_points(start,goal,&set,left,right,forward,step,xa,xb,ya,yb,angle,optimize);
    obstacle_set_free(&set);
    return m > 0 && write_points_reversed(forward,m,filename);
}

int rrt(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double exp, const char *filename, double step, int xa, int xb, int ya, int yb)
{
    return rrt_search(start,goal,poly,count,edges,exp,exp,filename,step,xa,xb,ya,yb,M_PI,0);
}
