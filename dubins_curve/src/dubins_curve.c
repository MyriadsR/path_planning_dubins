/**
* *********************************************************
*
* @file: dubins_curve.c
* @brief: dubins curve generation
* @author: xzr
* @date: 2025-01-04
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/

#include <dubins_curve.h>
#include <stdint.h>

#define UNPACK_DUBINS_INPUTS(alpha, beta)                                                                              \
  double sin_a = sin(alpha);                                                                                           \
  double sin_b = sin(beta);                                                                                            \
  double cos_a = cos(alpha);                                                                                           \
  double cos_b = cos(beta);                                                                                            \
  double cos_a_b = cos(alpha - beta);

/**
 * @brief LSL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LSL_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    double dx = dist + sin(alpha) - sin(beta), dy = cos(beta) - cos(alpha);
    double tangent = atan2(dy,dx);
    mode[0] = mode[2] = DUBINS_L;
    mode[1] = DUBINS_S;
    length[0] = mod2pi(tangent - alpha);
    length[1] = hypot(dx,dy);
    length[2] = mod2pi(beta - tangent);
    if (dist == 0 && fabs(pi2pi(alpha-beta)) <= 1e-14)
        length[0] = length[1] = length[2] = 0;
}

/**
 * @brief RSR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RSR_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    double dx = dist - sin(alpha) + sin(beta), dy = cos(alpha) - cos(beta);
    double tangent = atan2(dy,dx);
    mode[0] = mode[2] = DUBINS_R;
    mode[1] = DUBINS_S;
    length[0] = mod2pi(alpha - tangent);
    length[1] = hypot(dx,dy);
    length[2] = mod2pi(tangent - beta);
    if (dist == 0 && fabs(pi2pi(alpha-beta)) <= 1e-14)
        length[0] = length[1] = length[2] = 0;
}

/**
 * @brief LSR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LSR_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_lsr = -2 + pow(dist, 2) + 2 * cos_a_b + 2 * dist * (sin_a + sin_b);

    if (p_lsr < 0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_R;
    }
    else
    {
        p_lsr = sqrt(p_lsr);
        double t_lsr = mod2pi(-alpha + atan2(-cos_a - cos_b, dist + sin_a + sin_b) - atan2(-2.0, p_lsr));
        double q_lsr = mod2pi(-beta + atan2(-cos_a - cos_b, dist + sin_a + sin_b) - atan2(-2.0, p_lsr));
        length[0] = t_lsr;
        length[1] = p_lsr;
        length[2] = q_lsr;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief RSL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RSL_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rsl = -2 + pow(dist, 2) + 2 * cos_a_b - 2 * dist * (sin_a + sin_b);

    if (p_rsl < 0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_L;
    }
    else
    {
        p_rsl = sqrt(p_rsl);
        double t_rsl = mod2pi(alpha - atan2(cos_a + cos_b, dist - sin_a - sin_b) + atan2(2.0, p_rsl));
        double q_rsl = mod2pi(beta - atan2(cos_a + cos_b, dist - sin_a - sin_b) + atan2(2.0, p_rsl));
        length[0] = t_rsl;
        length[1] = p_rsl;
        length[2] = q_rsl;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_S;
        mode[2] = DUBINS_L;
    }
}

/**
 * @brief RLR
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RLR_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rlr = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;

    if (fabs(p_rlr) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
    else
    {
        p_rlr = mod2pi(2 * M_PI - acos(p_rlr));
        // p_rlr = mod2pi(acos(p_rlr));
        // double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + p_rlr / 2.0);
        // double q_rlr = mod2pi(alpha - beta - t_rlr + p_rlr);
        double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + mod2pi(p_rlr / 2.0));
        double q_rlr = mod2pi(alpha - beta - t_rlr + mod2pi(p_rlr));
        length[0] = t_rlr;
        length[1] = p_rlr;
        length[2] = q_rlr;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief RLR2, 当在o6区域时CCC类型会有两种路径
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void RLR_GET2(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    double p_rlr = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;

    if (fabs(p_rlr) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
    else
    {
        // p_rlr = mod2pi(2 * M_PI - acos(p_rlr));
        p_rlr = mod2pi(acos(p_rlr));
        // double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + p_rlr / 2.0);
        // double q_rlr = mod2pi(alpha - beta - t_rlr + p_rlr);
        double t_rlr = mod2pi(alpha - atan2(cos_a - cos_b, dist - sin_a + sin_b) + mod2pi(p_rlr / 2.0));
        double q_rlr = mod2pi(alpha - beta - t_rlr + mod2pi(p_rlr));
        length[0] = t_rlr;
        length[1] = p_rlr;
        length[2] = q_rlr;
        mode[0] = DUBINS_R;
        mode[1] = DUBINS_L;
        mode[2] = DUBINS_R;
    }
}

/**
 * @brief LRL
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LRL_GET(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    // double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;
    double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (-sin_a + sin_b)) / 8.0;

    if (fabs(p_lrl) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
    else
    {
        p_lrl = mod2pi(2 * M_PI - acos(p_lrl));
        // p_lrl = mod2pi(acos(p_lrl));
        double t_lrl = mod2pi(-alpha + atan2(-cos_a + cos_b, dist + sin_a - sin_b) + p_lrl / 2.0);
        // double q_lrl = mod2pi(beta - alpha - t_lrl + p_lrl);
        double q_lrl = mod2pi(mod2pi(beta) - alpha - t_lrl + mod2pi(p_lrl));
        length[0] = t_lrl;
        length[1] = p_lrl;
        length[2] = q_lrl;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
}

/**
 * @brief LRL2, 当在o6区域时CCC类型会有两种路径
 * @author xzr 2025-01-04 
 * @param alpha 初始位置(0, 0, alpha)
 * @param beta 目标位置(dist, 0, beta)
 * @param dist 目标位置(dist, 0, beta)
 * @param mode DubinsMode
 * @param length DubinsLength
*/
void LRL_GET2(const double alpha, const double beta, const double dist, int mode[], double length[])
{
    UNPACK_DUBINS_INPUTS(alpha, beta);
    // double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (sin_a - sin_b)) / 8.0;
    double p_lrl = (6.0 - pow(dist, 2) + 2.0 * cos_a_b + 2.0 * dist * (-sin_a + sin_b)) / 8.0;

    if (fabs(p_lrl) > 1.0)
    {
        length[0] = DUBINS_NONE;
        length[1] = DUBINS_NONE;
        length[2] = DUBINS_NONE;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
    else
    {
        // p_lrl = mod2pi(2 * M_PI - acos(p_lrl));
        p_lrl = mod2pi(acos(p_lrl));
        double t_lrl = mod2pi(-alpha + atan2(-cos_a + cos_b, dist + sin_a - sin_b) + p_lrl / 2.0);
        // double q_lrl = mod2pi(beta - alpha - t_lrl + p_lrl);
        double q_lrl = mod2pi(mod2pi(beta) - alpha - t_lrl + mod2pi(p_lrl));
        length[0] = t_lrl;
        length[1] = p_lrl;
        length[2] = q_lrl;
        mode[0] = DUBINS_L;
        mode[1] = DUBINS_R;
        mode[2] = DUBINS_L;
    }
}


typedef void (*CurveSolver)(double, double, double, int[], double[]);
static const CurveSolver solvers[] = {LSL_GET, RSR_GET, LSR_GET, RSL_GET, RLR_GET, LRL_GET};

double Best_Curve(double alpha, double beta, double dist, int mode[], double length[],
                  double best_length[], int best_mode[])
{
    double cost = DBL_MAX;
    for (int i = 0; i < 3; ++i) {
        best_mode[i] = DUBINS_NONE;
        best_length[i] = -1;
    }
    if (!isfinite(alpha) || !isfinite(beta) || !(dist >= 0) || !isfinite(dist)) return cost;
    if (dist == 0 && fabs(pi2pi(alpha-beta)) <= 1e-14) {
        for (int i = 0; i < 3; ++i) {
            best_mode[i] = mode[i] = i == 1 ? DUBINS_S : DUBINS_L;
            best_length[i] = length[i] = 0;
        }
        return 0;
    }
    for (size_t i = 0; i < sizeof(solvers)/sizeof(solvers[0]); ++i) {
        solvers[i](alpha,beta,dist,mode,length);
        double value = sum(length,3);
        if (length[0] >= 0 && value < cost) {
            cost = value;
            memcpy(best_mode,mode,3*sizeof(int));
            memcpy(best_length,length,3*sizeof(double));
        }
    }
    return cost;
}

static double shortest(const double start[], const double goal[], double curvature,
    DubinsSegments *path, double *alpha, double *beta, double *distance)
{
    double dx = goal[0]-start[0], dy = goal[1]-start[1], theta = atan2(dy,dx);
    *alpha = mod2pi(start[2]-theta);
    *beta = mod2pi(goal[2]-theta);
    *distance = hypot(dx,dy)*curvature;
    path->count = 3;
    int scratch_mode[3];
    double scratch_length[3];
    return Best_Curve(*alpha,*beta,*distance,scratch_mode,scratch_length,path->length,path->mode);
}

int dubins_plan(const double start[3], const double goal[3], double k, DubinsPlan *p)
{
    if (!p || !start || !goal || !(k > 0) || !isfinite(k)) return 0;
    memcpy(p->start,start,sizeof(p->start));
    memcpy(p->goal,goal,sizeof(p->goal));
    p->curvature = k;
    p->cost = shortest(start,goal,k,&p->shortest,&p->alpha,&p->beta,&p->distance);
    if (p->cost == DBL_MAX) return 0;
    const double *length = p->shortest.length;
    if (p->shortest.mode[1] != DUBINS_S) p->type = CCC;
    else if (length[0] >= M_PI) p->type = O1;
    else if (length[2] >= M_PI) p->type = O2;
    else if (length[1] >= 4) p->type = O3;
    else {
        double dx = p->distance, sx = sin(p->beta)-sin(p->alpha), cy = cos(p->beta)-cos(p->alpha);
        if (hypot(dx+sx,cy) >= 4) p->type = O4;
        else if (hypot(dx-sx,cy) >= 4) p->type = O5;
        else p->type = O6;
    }
    return 1;
}

int elong_judge(double start[], double goal[], double curvature)
{
    DubinsPlan plan;
    return dubins_plan(start,goal,curvature,&plan) ? plan.type : INVALID;
}

static int sample_count(const int mode[], int n, const double length[], double step)
{
    if (!mode || !length || n <= 0 || !(step > 0) || !isfinite(step)) return 0;
    int count = 1;
    for (int i = 0; i < n; ++i) {
        if (mode[i] < DUBINS_L || mode[i] > DUBINS_R || !(length[i] >= 0) || !isfinite(length[i])) return 0;
        double samples = length[i] > 0 ? fmax(1,ceil(length[i] / step)) : 0;
        if (samples > INT_MAX - count) return 0;
        count += (int)samples;
    }
    return count;
}

int InterpPath(double x[], double y[], double yaw[], const int mode[], int n,
    const double length[], double step, double curvature, int max_points)
{
    int count = sample_count(mode,n,length,step);
    if (!x || !y || !yaw || !count || count > max_points || !(curvature > 0) || !isfinite(curvature)) return 0;
    int index = 0;
    for (int i = 0; i < n; ++i) {
        double origin[3] = {x[index],y[index],yaw[index]};
        int samples = length[i] > 0 ? (int)fmax(1,ceil(length[i]/step)) : 0;
        for (int j = 1; j <= samples; ++j) {
            double next[3];
            NewPoseGet(mode[i],j == samples ? length[i] : j*step,curvature,origin,next);
            ++index;
            x[index] = next[0];
            y[index] = next[1];
            yaw[index] = next[2];
        }
    }
    return index + 1;
}

int ConvertToWorld(double x[], double y[], double yaw[], double sx, double sy,
    int count, double theta, double cost, double curvature, const char *filename)
{
    (void)cost;
    (void)curvature;
    if (!filename || !x || !y || !yaw || count < 1) return 0;
    FILE *file = fopen(filename,"a");
    if (!file) return 0;
    double c = cos(theta), s = sin(theta);
    int ok = 1;
    for (int i = 0; ok && i < count; ++i)
        ok = fprintf(file,"%.17g %.17g %.17g\n",sx+c*x[i]-s*y[i],sy+s*x[i]+c*y[i],
                     mod2pi(yaw[i]+theta)) >= 0;
    return fclose(file) == 0 && ok;
}

int dubins_write(const DubinsPlan *p, const DubinsSegments *path, double step, const char *filename)
{
    if (!p || !path || path->count > 8) return 0;
    int n = sample_count(path->mode,path->count,path->length,step);
    if (!n || (size_t)n > SIZE_MAX/sizeof(double)/3) return 0;
    double *x = malloc((size_t)n*3*sizeof(*x));
    if (!x) return 0;
    double *y = x+n, *yaw = y+n;
    x[0] = y[0] = yaw[0] = 0;
    int count = InterpPath(x,y,yaw,path->mode,path->count,path->length,step,p->curvature,n);
    int ok = ConvertToWorld(x,y,yaw,p->start[0],p->start[1],count,p->start[2],p->cost,p->curvature,filename);
    free(x);
    return ok;
}

double PathGen(double start[3], double goal[3], double curvature, double step, const char *filename)
{
    DubinsPlan p;
    if (!dubins_plan(start,goal,curvature,&p) || !dubins_write(&p,&p.shortest,step,filename)) return DBL_MAX;
    return p.cost;
}

int PathGen_ChkCollision(double start[3], double goal[3], double curvature, double step,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right)
{
    DubinsPlan p;
    return !(step > 0) || !dubins_plan(start,goal,curvature,&p) ||
        chk_dubins_collision(p.shortest.mode,p.shortest.length,curvature,start,poly,count,edges,left,right);
}

/* At the upper O6 threshold a feasible seed is either an alternate Dubins path
   or a full turn added to the shortest path. Store the turn in the seed itself. */
static double upper_seed(const DubinsPlan *p, DubinsSegments *seed)
{
    *seed = p->shortest;
    seed->length[0] += 2*M_PI;
    double best = p->cost + 2*M_PI;
    for (size_t i = 0; i < sizeof(solvers)/sizeof(solvers[0]); ++i) {
        DubinsSegments candidate = {.count = 3};
        solvers[i](p->alpha,p->beta,p->distance,candidate.mode,candidate.length);
        if (candidate.length[0] < 0 || !memcmp(candidate.mode,p->shortest.mode,3*sizeof(int))) continue;
        double total = sum(candidate.length,3);
        if (total > p->cost + 1e-13 && total < best) {
            best = total;
            *seed = candidate;
        }
    }
    return best;
}

double min_curv(double start[], double goal[], int mode[], double length[], double curvature)
{
    DubinsPlan p;
    DubinsSegments seed;
    if (!dubins_plan(start,goal,curvature,&p)) {
        for (int i = 0; i < 3; ++i) {
            mode[i] = DUBINS_NONE;
            length[i] = -1;
        }
        return DBL_MAX;
    }
    double cost = upper_seed(&p,&seed);
    memcpy(mode,seed.mode,3*sizeof(int));
    memcpy(length,seed.length,3*sizeof(double));
    return cost;
}

/* Insert two equal straight legs on opposite headings around a semicircle. */
static int extend_semicircle(const DubinsSegments *seed, int i, double extra, DubinsSegments *path)
{
    if (seed->mode[i] == DUBINS_S || seed->length[i] < M_PI || extra < 0) return 0;
    int n = 0;
    for (int j = 0; j < seed->count; ++j) {
        if (j == i) {
            double half = (seed->length[i]-M_PI)/2;
            const int modes[] = {seed->mode[i],DUBINS_S,seed->mode[i],DUBINS_S,seed->mode[i]};
            const double lengths[] = {half,extra/2,M_PI,extra/2,half};
            memcpy(path->mode+n,modes,sizeof(modes));
            memcpy(path->length+n,lengths,sizeof(lengths));
            n += 5;
        } else {
            path->mode[n] = seed->mode[j];
            path->length[n++] = seed->length[j];
        }
    }
    path->count = n;
    return 1;
}

static void extend_straight(const DubinsSegments *base, double extra, int dir, DubinsSegments *path)
{
    double straight = base->length[1];
    double lo = 0, hi = fmin(M_PI/2, (straight+extra)/4);
    double gamma, leg, remaining;
    if (straight == 4 && extra >= 2*M_PI-4) {
        gamma = M_PI/2;
        leg = (extra-(2*M_PI-4))/2;
        remaining = 0;
    } else {
        for (int j = 0; j < 60; ++j) {
            double g = (lo+hi)/2;
            double a = (straight+extra)/2 - 2*g;
            if (2*(a*cos(g)+2*sin(g)) > straight) lo = g;
            else hi = g;
        }
        gamma = (lo+hi)/2;
        leg = fmax(0,(straight+extra)/2-2*gamma);
        remaining = 0; /* The bracket solves for both legs spanning all of S. */
    }
    int turn = dir == ELON_L ? DUBINS_L : DUBINS_R;
    *path = (DubinsSegments){8,{base->mode[0],turn,DUBINS_S,2-turn,DUBINS_S,turn,DUBINS_S,base->mode[2]},
        {base->length[0],gamma,leg,2*gamma,leg,gamma,remaining,base->length[2]}};
}

/* Prefix cost plus optimal remaining cost is nondecreasing by the triangle
   inequality. It can jump across an O6 gap, so verify the residual. */
static int extend_prefix(const DubinsPlan *p, int turn, double target, DubinsSegments *path)
{
    double lo = 0, hi = 2*M_PI;
    for (int i = 0; i < 60; ++i) {
        double g = (lo+hi)/2, pose[3], alpha, beta, distance;
        DubinsSegments tail;
        NewPoseGet(turn,g,p->curvature,p->start,pose);
        double cost = shortest(pose,p->goal,p->curvature,&tail,&alpha,&beta,&distance);
        if (cost == DBL_MAX) return 0;
        if (fabs(g+cost-target) <= 2e-12*fmax(1,target)) {
            *path = (DubinsSegments){4,{turn,tail.mode[0],tail.mode[1],tail.mode[2]},
                {g,tail.length[0],tail.length[1],tail.length[2]}};
            return 1;
        }
        if (g+cost < target) lo = g;
        else hi = g;
    }
    return 0;
}

int dubins_extend(const DubinsPlan *p, double extra, int dir, DubinsSegments *path)
{
    if (!p || !path || !isfinite(extra) || extra < 0 || (dir != ELON_L && dir != ELON_R)) return 0;
    if (extra <= 1e-9) {
        *path = p->shortest;
        return 1;
    }
    if (p->type == CCC || p->type == O1 || p->type == O2)
        return extend_semicircle(&p->shortest,p->type == CCC ? 1 : p->type == O1 ? 0 : 2,extra,path);
    if (p->type == O3) {
        extend_straight(&p->shortest,extra,dir,path);
        return 1;
    }
    if (p->type < O4 || p->type > O6) return 0;
    double target = p->cost + extra;
    DubinsSegments seed = p->shortest;
    if (p->type == O6) {
        double lower = upper_seed(p,&seed);
        if (fabs(target-lower) <= 8*DBL_EPSILON*fmax(1,lower)) {
            *path = seed;
            return 1;
        }
        if (target > lower) {
            for (int i = 0; i < 3; ++i)
                if (extend_semicircle(&seed,i,target-lower,path)) return 1;
        } else {
            int m[3];
            double l[3], upper = -1;
            CurveSolver short_ccc[] = {LRL_GET2,RLR_GET2};
            for (int i = 0; i < 2; ++i) {
                short_ccc[i](p->alpha,p->beta,p->distance,m,l);
                if (l[0] >= 0) {
                    double end = sum(l,3);
                    if (fabs(target-end) <= 1e-12) {
                        *path = (DubinsSegments){3,{m[0],m[1],m[2]},{l[0],l[1],l[2]}};
                        return 1;
                    }
                    upper = fmax(upper,end);
                }
            }
            if (target > upper) return 0;
        }
    }
    if (extra >= 2*M_PI) {
        seed = p->shortest;
        seed.length[0] += 2*M_PI;
        return extend_semicircle(&seed,0,extra-2*M_PI,path);
    }
    int turn = p->type == O4 ? DUBINS_R : DUBINS_L;
    return extend_prefix(p,turn,target,path) || extend_prefix(p,2-turn,target,path);
}

int Dubins_Elongation_Dir(double start[3], double goal[3], double curvature, double step,
    double extra, const char *filename, int dir)
{
    DubinsPlan p;
    DubinsSegments path;
    if (!isfinite(extra) || (dir != ELON_L && dir != ELON_R)) return 0;
    if (extra <= 1e-9) return PathGen(start,goal,curvature,step,filename) != DBL_MAX;
    return dubins_plan(start,goal,curvature,&p) && dubins_extend(&p,extra,dir,&path) &&
           dubins_write(&p,&path,step,filename);
}

int Dubins_Elongation(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation_Dir(start,goal,curvature,step,extra,filename,ELON_L);
}

int elong_o3_dir(double start[3], double goal[3], double curvature, double step, double extra, const char *filename, int dir)
{
    return Dubins_Elongation_Dir(start,goal,curvature,step,extra,filename,dir);
}

int elong_o3(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return elong_o3_dir(start,goal,curvature,step,extra,filename,ELON_L);
}

int elong_ccc(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation(start,goal,curvature,step,extra,filename);
}

int elong_o1(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation(start,goal,curvature,step,extra,filename);
}

int elong_o2(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation(start,goal,curvature,step,extra,filename);
}

int elong_o4(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation(start,goal,curvature,step,extra,filename);
}

int elong_o5(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation(start,goal,curvature,step,extra,filename);
}

int elong_o6(double start[3], double goal[3], double curvature, double step, double extra, const char *filename)
{
    return Dubins_Elongation(start,goal,curvature,step,extra,filename);
}
