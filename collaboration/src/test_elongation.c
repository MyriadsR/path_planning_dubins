#include <collaboration.h>

// 浙大论文结果复现
int main(int argc, char **argv)
{
    double max_curv = argc > 1 ? strtod(argv[1],NULL) : 1;
    if (!(max_curv > 0) || !isfinite(max_curv)) return 1;
    double step = 0.01;

    double goal[][3] = {{sqrt(3), 0, 0},
                        {0, 1, 0},
                        {-sqrt(3), 2, 0},
                        {-sqrt(3), 0, 0},
                        {-sqrt(3), -2, 0},
                        {0, -1, 0}};
    
    // case A
    // double start[][3] = {{3.5313, -0.8619, 0.5305},
    //                     {1.2238, 0.9698, 4.8689},
    //                     {-3.5775, 1.3472, 1.6328},
    //                     {1.6878, 0.9028, 2.5119},
    //                     {2.9336, 0.0854, 5.4582},
    //                     {1.1577, -0.0281, 5.1353}};

    // case B
    double start[][3] = {{4.3627, -1.0457, 6.0141},
                        {-2.3376, 0.2700, 0.2919},
                        {2.1806, 3.3248, 5.0283},
                        {-0.8038, 3.4410, 0.8915},
                        {-4.5537, -1.3816, 2.6500},
                        {1.5350, -0.2869, 5.7537}};

    // case C
    // double start[][3] = {{1.8829, 4.4956, 0.7477},
    //                     {-0.9264, 0.0596, 3.1313},
    //                     {-3.1202, 1.1104, 6.0302},
    //                     {-4.4641, 1.4021, 0.5136},
    //                     {1.6253, -3.9714, 3.9600},
    //                     {-0.7889, -2.7028, 1.4063}};

    double cost[6];

    // 生成dubins曲线
    for (int i = 0; i < 6; i++)
    {
        char filename[50];
        sprintf(filename, "output%d.txt", i);
        
        FILE *file = fopen(filename, "w");
        if (!file || fclose(file)) return 1;
        cost[i] = PathGen(start[i], goal[i], max_curv, step, filename);
        if (cost[i] == DBL_MAX) return 1;
    }

    // 找最大cost
    double max = cost[0];
    int n = sizeof(cost) / sizeof(cost[0]);

    for (int i = 0; i < n; i++)
    {
        if( max < cost[i] ) 
            max = cost[i];
    }
    /* O6 can have a gap in achievable lengths. Raise the common target to
       the first feasible upper endpoint and recheck the other aircraft. */
    double target = max;
    for (int pass = 0; pass < n; ++pass) {
        double previous = target;
        for (int i = 0; i < n; ++i) {
            DubinsPlan plan;
            DubinsSegments path;
            if (!dubins_plan(start[i],goal[i],max_curv,&plan)) return 1;
            if (dubins_extend(&plan,target-cost[i],ELON_L,&path)) continue;
            if (plan.type != O6) return 1;
            int mode[3];
            double length[3];
            double feasible = min_curv(start[i],goal[i],mode,length,max_curv);
            if (feasible <= target || feasible == DBL_MAX) return 1;
            target = feasible;
        }
        if (target == previous) break;
    }
    printf("longest minimum=%.9f common feasible length=%.9f\n",max/max_curv,target/max_curv);

    // 按照最大路径进行增长
    for (int i = 0; i < 6; i++)
    {
        char filename[50];
        sprintf(filename, "output_elongation%d.txt", i);

        FILE *file = fopen(filename, "w");
        if (!file || fclose(file)) return 1;
        if (!Dubins_Elongation(start[i], goal[i], max_curv, step, target - cost[i], filename)) return 1;
    }
    
    return 0;
}