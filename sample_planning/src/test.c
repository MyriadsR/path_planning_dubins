#include <rrt_planner.h>
int main(int argc, char **argv)
{
    srand(argc > 1 ? (unsigned)strtoul(argv[1],NULL,10) : (unsigned)time(NULL)); // 让每次开始生成的随机点都不同

    // case A
    // Node start = {0, 0, NULL, 0}; // 起点
    // Node goal = {90, 90, NULL, 0}; // 目标点
    // double poly[3][MAX_VERTICES][2] = {
    // {{20.0, 0.0}, {60.0, 0.0}, {60.0, 30.0}, {40.0, 45.0}, {20.0, 30.0}, {20.0, 0.0}},
    // {{60.0, 60.0}, {80.0, 60.0}, {80.0, 80.0}, {60.0, 80.0}, {60.0, 60.0}},
    // {{20.0, 60.0}, {40.0, 60.0}, {40.0, 80.0}, {20.0, 80.0}, {20.0, 60.0}}
    // };
    // int seg_counts[3] = {5, 4, 4};
    // double exp = 3;
    // int len = sizeof(seg_counts)/sizeof(seg_counts[0]);

    // case B
    // Node start[6] = {{0, 0, NULL, 0},// 起点
    //                  {3, 40, NULL, 0}, 
    //                  {5, 80, NULL, 0}, 
    //                  {80, 5, NULL, 0}, 
    //                  {40, 5, NULL, 0},
    //                  {5, 55, NULL, 0}}; 
    // Node goal = {95, 95, NULL, 0};     // 目标点
    // double poly[14][MAX_VERTICES][2] = {
    //     {{10.0, 10.0}, {20.0, 10.0}, {20.0, 20.0}, {10.0, 20.0}, {10.0, 10.0}},
    //     {{20.0, 30.0}, {40.0, 30.0}, {40.0, 50.0}, {20.0, 50.0}, {20.0, 30.0}},
    //     {{60.0, 20.0}, {90.0, 20.0}, {90.0, 30.0}, {60.0, 30.0}, {60.0, 20.0}},
    //     {{50.0, 40.0}, {60.0, 40.0}, {60.0, 50.0}, {50.0, 50.0}, {50.0, 40.0}},
    //     {{20.0, 70.0}, {30.0, 70.0}, {45.0, 80.0}, {30.0, 90.0}, {20.0, 90.0}, {20.0, 70.0}},
    //     {{65.0, 60.0}, {70.0, 60.0}, {70.0, 85.0}, {65.0, 85.0}, {65.0, 60.0}},
    //     {{75.0, 40.0}, {85.0, 40.0}, {80.0, 55.0}, {75.0, 40.0}},
    //     {{80.0, 80.0}, {85.0, 80.0}, {83.0, 70.0}, {80.0, 80.0}},
    //     {{30.0, 15.0}, {45.0, 15.0}, {30.0, 20.0}, {30.0, 15.0}},
    //     {{50.0, 70.0}, {60.0, 70.0}, {50.0, 85.0}, {50.0, 70.0}},
    //     {{45.0, 55.0}, {55.0, 60.0}, {40.0, 65.0}, {45.0, 55.0}},
    //     {{45.0, 90.0}, {60.0, 90.0}, {60.0, 95.0}, {45.0, 95.0}, {45.0, 90.0}},
    //     {{40.0, 20.0}, {55.0, 25.0}, {50.0, 35.0}, {40.0, 20.0}},
    //     {{25.0, 55.0}, {35.0, 60.0}, {25.0, 65.0}, {25.0, 55.0}}
    // };
    // double exp = 2;     

    // for (size_t i = 0; i < sizeof(start) / sizeof(start[0]); i++)
    // {
    //     int flag = 0;
    //     char filename[50]; 
    //     sprintf(filename, "./output%d.txt", (int)i);
    //     // 找15次基本都能找到
    //     for (size_t j = 0; j < 15; j++)
    //     {
    //         int seg_counts[14] = {4, 4, 4, 4, 5, 4, 3, 3, 3, 3, 3, 4, 3, 3};
    //         int len = sizeof(seg_counts)/sizeof(seg_counts[0]);
    //         printf("The %d loop.", j);
    //         // rrt(start, goal, poly, 3, seg_counts, exp);
    //         if (rrt_star(start[i], goal, poly, len, seg_counts, exp, filename))
    //         {
    //             flag++;
    //             break;
    //         }
    //     }
    //     if (flag == 0)
    //     {
    //         printf("can't find path!");
    //     }
    // }

    // case C
    // Node start[3] = {{0, 5, NULL, 0},// 起点
    //                  {0, 20, NULL, 0}, 
    //                  {0, 35, NULL, 0}}; 
    Node start[3] = {{0, 0, NULL, 0},
                    {0, 50, NULL, 0},
                    {0, 100, NULL, 0}};// 起点; 

    // Node goal[3] = {{85, 86, NULL, 10000},
    //             {90, 88, NULL, 10000},
    //             {85, 90, NULL, 10000}};     // 目标点cost设置为较大的值
    Node goal[3] = {{100, 20, NULL, 10000},
                    {100, 50, NULL, 10000},
                    {100, 80, NULL, 10000}};     // 目标点cost设置为较大的值
    // double poly[5][MAX_VERTICES][2] = {
    //     {{25.0, 15.0}, {35.0, 15.0}, {35.0, 25.0}, {25.0, 25.0}, {25.0, 15.0}},
    //     {{30.0, 60.0}, {50.0, 60.0}, {50.0, 80.0}, {30.0, 80.0}, {30.0, 60.0}},
    //     {{70.0, 30.0}, {90.0, 30.0}, {90.0, 50.0}, {70.0, 50.0}, {70.0, 30.0}},
    //     {{35.0, 40.0}, {45.0, 40.0}, {45.0, 50.0}, {35.0, 50.0}, {35.0, 40.0}},
    //     {{5.0, 50.0}, {15.0, 50.0}, {15.0, 60.0}, {5.0, 60.0}, {5.0, 50.0}}
    // };

    // 障碍物可以随机生成，也可以指定障碍物位置和大小，用obs.txt存储障碍物信息
    double poly[6][MAX_VERTICES][2];
    memset(poly, 0, sizeof(poly));

    int num = 6;
    int seg_counts[6] = {4, 4, 4, 4, 4, 4};
    int len = sizeof(seg_counts)/sizeof(seg_counts[0]); 
    double max_curv = 0.25;
    double step = 25; 
    double angle = 80 * M_PI / 180;

    double dist = 35;
    int rang_length[2] = {10, 90};
    int rang_width[2] = {10, 90};
    int length[2] = {10, 15};
    int width[2] = {10, 15};
    double avoid[6][2];
    for (int i = 0; i < 3; ++i) {
        avoid[2*i][0] = start[i].x;
        avoid[2*i][1] = start[i].y;
        avoid[2*i+1][0] = goal[i].x;
        avoid[2*i+1][1] = goal[i].y;
    }
    int generated = 0;
    for (int attempt = 0; attempt < 100 && generated != num; ++attempt)
        generated = rand_gen_rec_obs_multi(poly,num,dist,rang_length,rang_width,length,width,avoid,6);
    if (generated != num) return 1;

    // 输出障碍物
    FILE *file;
    file = fopen("./obs.txt", "w");
    if (!file) return 1;
    for (int i = 0; i < num; i++)
    {
        for (int j = 0; j < 5; j++)
        {
            fprintf(file, "%f %f\n", poly[i][j][0], poly[i][j][1]);
        }
    }
    if (ferror(file)) { fclose(file); return 1; }
    if (fclose(file)) return 1;

    // // 读取障碍物
    // FILE *obs_file;
    // obs_file = fopen("../../sample_planning/bin/obs.txt", "r");
    // int obs_num = 6;

    // for (size_t i = 0; i < obs_num; i++)
    // {
    //     for (int j = 0; j < 5; j++)
    //     {
    //         fscanf(obs_file, "%lf %lf", &poly[i][j][0], &poly[i][j][1]);
    //     }
    // }
    
    int xa = 0, xb = 100, ya = 0, yb = 100;

    for (size_t i = 0; i < sizeof(start) / sizeof(start[0]); i++)
    {
        double exp_left = 2.5 / max_curv;     // 最大间距，一般设置为 2 * r
        double exp_left_min = 0;     // 最小间距，一般设置为 r
        double exp_right = 2; 
        int find_flag = 0;
        char filename[50]; 
        sprintf(filename, "./output%d.txt", (int)i);
        // 找5次，找不到逐渐递减exp_left
        while (exp_left >= exp_left_min)
        {
            int flag = 0;
            for (int j = 0; j < 5; j++)
            {

    
                // rrt(start, goal, poly, 3, seg_counts, exp);
                // rrt_star(start[i], goal[i], poly, len, seg_counts, exp_left, filename, step, xa, xb, ya, yb)
                // rrt_star_geo(start[i], goal[i], poly, len, seg_counts, exp_left, exp_right, filename, step, xa, xb, ya, yb, angle)
                if (rrt_star_geo(start[i], goal[i], poly, len, seg_counts, exp_left, exp_right, filename, step, xa, xb, ya, yb, angle))
                {
                    flag++;
                    break;
                }
            }
            if (flag > 0)
            {
                find_flag++;
                break;
            }
            exp_left -= 1;
        }
        if (find_flag == 0)
        {
            fprintf(stderr,"Path search failed\n");
            return 1;
        }
    }

    return 0;
}