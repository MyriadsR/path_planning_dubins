#include <rrt_planner.h>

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

int rrt_build_tree(Node tree[], int capacity, Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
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
    if (chk_LR_line_exp_collision(point,poly,count,edges,left,right)) return 0;
    if (!distance(goal,start)) return 1;
    for (int attempt = 0; n < capacity-1 && attempt < 20*MAX_NODES; ++attempt) {
        Node target = rand() < RAND_MAX/10 ? goal : random_sample(xa,xb,ya,yb);
        Node *nearest = nearest_node(tree,n,target);
        Node next = steer(nearest,target,step,xa,xb,ya,yb);
        int duplicate = 0;
        for (int i = 0; i < n && !duplicate; ++i)
            duplicate = fabs(next.x-tree[i].x) < 1e-9 && fabs(next.y-tree[i].y) < 1e-9;
        if (duplicate) continue;
        if (optimize) {
            next.parent = nearest_in_neighborhood_angle(tree,n,next,angle,poly,count,edges,left,right);
            if (!next.parent) continue;
        } else {
            double line[2][2] = {{nearest->x,nearest->y},{next.x,next.y}};
            if (chk_LR_line_exp_collision(line,poly,count,edges,left,right)) continue;
        }
        next.cost = next.parent->cost + distance(*next.parent,next);
        tree[n++] = next;
        Node *added = &tree[n-1];
        if (optimize) rewire_angle(tree,n,added,poly,count,edges,left,right,angle);
        double last = distance(next,goal);
        if (last > step) continue;
        if (last > 0) {
            double line[2][2] = {{next.x,next.y},{goal.x,goal.y}};
            if (!chk_angle_range(added,&goal,angle) ||
                chk_LR_line_exp_collision(line,poly,count,edges,left,right)) continue;
            goal.parent = added;
            goal.cost = added->cost + last;
            tree[n] = goal;
            added = &tree[n];
        }
        Node *root = added;
        for (int i = 0; root->parent && i < n; ++i) root = root->parent;
        return root == tree ? (int)(added-tree)+1 : 0;
    }
    return 0;
}

int rrt_search(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double left, double right, const char *filename, double step, int xa, int xb, int ya, int yb,
    double angle, int optimize)
{
    Node tree[MAX_NODES];
    int n = rrt_build_tree(tree,MAX_NODES,start,goal,poly,count,edges,left,right,step,
                           xa,xb,ya,yb,angle,optimize);
    return n > 0 && get_path(&tree[n-1],filename);
}

int rrt(Node start, Node goal, double poly[][MAX_VERTICES][2], int count, int edges[],
    double exp, const char *filename, double step, int xa, int xb, int ya, int yb)
{
    return rrt_search(start,goal,poly,count,edges,exp,exp,filename,step,xa,xb,ya,yb,M_PI,0);
}
