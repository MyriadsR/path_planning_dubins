#include "check.h"
#include <rrt_planner.h>
#include <route.h>

static void nodes(void)
{
    Node a = {0,-.01,NULL,0}, b = {1,0,&a,1}, c = {2,-.01,&b,2};
    CHECK(chk_angle_range(&b,&c,.03));
    CHECK(!chk_angle_range(&b,&c,.01));
    CHECK(chk_angle_range(&a,&b,0));
    c = steer(&b,c,5,-5,5,-5,5);
    CHECK(c.x == 2 && c.y == -.01 && c.parent == &b);
    Node tree[] = {{0,0,NULL,0},{5,5,NULL,0},{9,2,NULL,0}};
    tree[1].parent = tree;
    tree[1].cost = hypot(5,5);
    tree[2].parent = tree+1;
    tree[2].cost = tree[1].cost+hypot(4,3);
    Node next = {10,0,&tree[2],16};
    int edges[] = {4};
    double poly[1][MAX_VERTICES][2], center[] = {5,0};
    gen_rec_obs(poly[0],1,1,center);
    CHECK(nearest_in_neighborhood(tree,1,(Node){1,0,tree,1},NULL,0,NULL,0) == tree);
    CHECK(nearest_in_neighborhood(tree,3,next,poly,1,edges,0) == &tree[1]);
    next = (Node){120,0,&tree[2],0};
    CHECK(nearest_in_neighborhood(tree,3,next,NULL,0,NULL,0) == &tree[2]);
    Node t[] = {{0,0,NULL,0},{0,20,NULL,20},{10,10,NULL,0},{70,10,NULL,0},{9,9,NULL,0}};
    t[1].parent = t;
    t[2].parent = t+1;
    t[2].cost = 20+hypot(10,10);
    t[3].parent = t+2;
    t[3].cost = t[2].cost+60;
    t[4].parent = t;
    t[4].cost = hypot(9,9);
    rewire_angle(t,5,t+4,NULL,0,NULL,0,0,.5);
    CHECK(!t[0].parent && t[2].parent == t+1); /* Changing incoming heading would invalidate the child. */
    rewire(t,5,t+4,NULL,0,NULL,0);
    CHECK(!t[0].parent && t[2].parent == t+4);
    CHECK(t[3].parent == t+2);
    for (int i = 1; i < 5; ++i) {
        Node *node = t+i;
        CLOSE(node->cost,node->parent->cost+hypot(node->x-node->parent->x,node->y-node->parent->y),1e-12);
        for (int j = 0; node && node != t && j < 5; ++j) node = node->parent;
        CHECK(node == t);
    }
    CHECK(!get_path(t,"missing_directory/path.txt"));

    /* Pruning: unobstructed zigzag collapses to exact 2-point straight line. */
    Point zig[] = {{0,0,0},{3,4,0},{6,1,0},{10,5,0},{15,2,0},{20,0,0}};
    int m = rrt_prune_path(zig,6,NULL,0,NULL,0,0,0,20,0,10,M_PI);
    CHECK(m == 2 && zig[0].x == 0 && zig[0].y == 0 && zig[1].x == 20 && zig[1].y == 0);

    /* Pruning around an obstacle removes redundant nodes, tightens corners,
       and strictly preserves obstacle clearance and angle constraints. */
    double box[1][MAX_VERTICES][2], mid[] = {10,5};
    gen_rec_obs(box[0],4,4,mid);
    Point detour[] = {{0,5,0},{3,8,0},{6,11,0},{10,12,0},{14,11,0},{17,8,0},{20,5,0}};
    double orig_len = 0;
    for (int i = 1; i < 7; ++i) orig_len += hypot(detour[i].x-detour[i-1].x,detour[i].y-detour[i-1].y);
    int pm = rrt_prune_path(detour,7,box,1,edges,0.5,0.5,0,20,0,15,M_PI/2);
    CHECK(pm >= 3 && pm <= 4);
    CHECK(detour[0].x == 0 && detour[0].y == 5 && detour[pm-1].x == 20 && detour[pm-1].y == 5);
    double pruned_len = 0;
    for (int i = 1; i < pm; ++i) {
        double seg[][2] = {{detour[i-1].x,detour[i-1].y},{detour[i].x,detour[i].y}};
        CHECK(!chk_LR_line_exp_collision(seg,box,1,edges,0.5,0.5));
        pruned_len += hypot(detour[i].x-detour[i-1].x,detour[i].y-detour[i-1].y);
        if (i+1 < pm) {
            double a1 = atan2(detour[i].y-detour[i-1].y,detour[i].x-detour[i-1].x);
            double a2 = atan2(detour[i+1].y-detour[i].y,detour[i+1].x-detour[i].x);
            CHECK(fabs(pi2pi(a2-a1)) <= M_PI/2 + 1e-12);
        }
    }
    CHECK(pruned_len < orig_len - 2.0);

    /* Unobstructed direct line-of-sight fast path in rrt_build_tree. */
    Node direct_tree[MAX_NODES];
    int dn = rrt_build_tree(direct_tree,MAX_NODES,(Node){0,0,NULL,0},(Node){20,10,NULL,0},
                            NULL,0,NULL,0,0,3,0,20,0,15,M_PI/2,1);
    CHECK(dn == 2 && direct_tree[1].parent == direct_tree);
}

static void search(int variant)
{
    Node start = {0,5,NULL,0}, goal = {20,5,NULL,0};
    double poly[1][MAX_VERTICES][2], center[] = {10,5};
    gen_rec_obs(poly[0],4,4,center);
    int edges[] = {4};
    char name[32];
    snprintf(name,sizeof(name),"tree%d.txt",variant);
    for (int seed = 1; seed <= 6; ++seed) {
        Node tree[MAX_NODES];
        srand(seed);
        double angle = variant == 2 ? M_PI/2 : M_PI;
        int used = rrt_build_tree(tree,MAX_NODES,start,goal,poly,1,edges,.3,.3,3,0,20,0,15,angle,variant != 0);
        CHECK(used >= 3 && used <= MAX_NODES && tree[0].parent == NULL);
        for (int j = 1; j < used; ++j) {
            Node *parent = tree[j].parent;
            int present = 0;
            for (int k = 0; k < used; ++k) present |= parent == &tree[k];
            CHECK(present);
            double line[][2] = {{parent->x,parent->y},{tree[j].x,tree[j].y}};
            CHECK(!chk_line_exp_collision(line,poly,1,edges,.3));
            CHECK(chk_angle_range(parent,&tree[j],angle));
            CHECK(tree[j].cost > parent->cost);
            CLOSE(tree[j].cost,parent->cost+hypot(parent->x-tree[j].x,parent->y-tree[j].y),1e-11);
        }
        Node tiny[3] = {0};
        tiny[2].x = 1234;
        CHECK(!rrt_build_tree(tiny,2,start,goal,poly,1,edges,0,0,3,0,20,0,15,angle,variant != 0));
        CHECK(tiny[2].x == 1234);
        srand(seed);
        int ok;
        if (!variant) ok = rrt(start,goal,poly,1,edges,.3,name,3,0,20,0,15);
        else if (variant == 1) ok = rrt_star(start,goal,poly,1,edges,.3,name,3,0,20,0,15);
        else ok = rrt_star_geo(start,goal,poly,1,edges,.3,.3,name,3,0,20,0,15,M_PI/2);
        CHECK(ok);
        double (*path)[3];
        int n = read_points(name,2,&path);
        CHECK(n >= 3 && n <= MAX_NODES);
        CHECK(path[0][0] == goal.x && path[0][1] == goal.y && path[n-1][0] == start.x && path[n-1][1] == start.y);
        for (int j = n-1; j > 0; --j) {
            double line[][2] = {{path[j][0],path[j][1]},{path[j-1][0],path[j-1][1]}};
            CHECK(!chk_line_exp_collision(line,poly,1,edges,.3));
            for (int k = 0; k < j; ++k) CHECK(hypot(path[k][0]-path[j][0],path[k][1]-path[j][1]) > 1e-10);
            if (j < n-1 && variant == 2) {
                double incoming = atan2(path[j][1]-path[j+1][1],path[j][0]-path[j+1][0]);
                double outgoing = atan2(path[j-1][1]-path[j][1],path[j-1][0]-path[j][0]);
                CHECK(fabs(pi2pi(outgoing-incoming)) <= M_PI/2+1e-12);
            }
        }
        free(path);
    }
    center[0] = start.x; center[1] = start.y;
    gen_rec_obs(poly[0],1,1,center);
    CHECK(!rrt(start,goal,poly,1,edges,0,name,3,0,20,0,15));
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (!strcmp(argv[1],"nodes")) nodes();
    else search(atoi(argv[1]));
    return 0;
}
