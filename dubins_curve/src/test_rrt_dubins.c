#include <stdio.h>
#include <stdlib.h>
#include <dubins_curve.h>
#include <math_help.h>

int main()
{
    int file_num = 3;       // 对应几个飞行器
    double init_angle[3] = {M_PI / 4, 0.0, 7 * M_PI / 4};       // 每个飞行器对应的初始角度
    double final_angle[3] = {7 * M_PI / 4, 0.0, M_PI / 4};       // 每个飞行器对应的目标角度
    int num = 1000;         // 节点最大数目
    int count = 0;
    double max_curv;
    double step = 0.01;
    Point points[num];

    // case A
    // double poly[3][MAX_VERTICES][2] = {
    // {{20.0, 0.0}, {60.0, 0.0}, {60.0, 30.0}, {40.0, 45.0}, {20.0, 30.0}, {20.0, 0.0}},
    // {{60.0, 60.0}, {80.0, 60.0}, {80.0, 80.0}, {60.0, 80.0}, {60.0, 60.0}},
    // {{20.0, 60.0}, {40.0, 60.0}, {40.0, 80.0}, {20.0, 80.0}, {20.0, 60.0}}
    // };
    // int seg_counts[3] = {5, 4, 4};    
    
    // case B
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

    // case C
    // double poly[3][MAX_VERTICES][2] = {
    //     {{25.0, 15.0}, {35.0, 15.0}, {35.0, 25.0}, {25.0, 25.0}, {25.0, 15.0}},
    //     {{30.0, 60.0}, {50.0, 60.0}, {50.0, 80.0}, {30.0, 80.0}, {30.0, 60.0}},
    //     {{70.0, 30.0}, {90.0, 30.0}, {90.0, 50.0}, {70.0, 50.0}, {70.0, 30.0}}
    // };

    // case D
    double poly[6][MAX_VERTICES][2];

    // 读取障碍物
    FILE *obs_file;
    obs_file = fopen("../../sample_planning/bin/obs.txt", "r");
    int obs_num = 6;

    for (size_t i = 0; i < obs_num; i++)
    {
        for (size_t j = 0; j < 5; j++)
        {
            fscanf(obs_file, "%lf %lf", &poly[i][j][0], &poly[i][j][1]);
        }
    }

    // 用dubins连接
    // int seg_counts[14] = {4, 4, 4, 4, 5, 4, 3, 3, 3, 3, 3, 4, 3, 3};
    int seg_counts[6] = {4, 4, 4, 4, 4, 4};
    double exp_l = 1;
    double exp_r = 1;
    int len = sizeof(seg_counts) / sizeof(seg_counts[0]);

    // 读取rrt数据
    FILE *old, *new;
    for (size_t i = 0; i < file_num; i++)
    {
        char filename_old[50];
        char filename_new[50];
        sprintf(filename_old, "../../sample_planning/bin/output%d.txt", i);
        sprintf(filename_new, "../bin/output_reverse%d.txt", i);
        old = fopen(filename_old, "r");
        new = fopen(filename_new, "w");
        reverse(old, new);
    }
    fclose(old);
    fclose(new);

    // 将rrt*数据用dubins曲线连接
    for (size_t j = 0; j < file_num; j++)
    {
        char filename_out[50];
        char filename_new[50];
        sprintf(filename_out, "./output_rrt_dubins%d.txt", j);
        sprintf(filename_new, "../bin/output_reverse%d.txt", j);

        // 删除原本文件
        if (remove(filename_out) == 0)
            printf("Removed %s.", filename_out);
        else
            perror("remove");

        new = fopen(filename_new, "r");

        // 读取文件内容到数组
        while (fscanf(new, "%lf %lf", &points[count].x, &points[count].y) == 2)
        {
            count++;
            if (count >= num)
                break; // 防止数组越界
        }
        
        int collision_flag;
        for (size_t i = 0; i < count - 2; i++)
        {
            max_curv = 0.25;

            printf("The %d rrt segment.\n", i);
            double start[3], goal[3];
            if (i == 0)
            {
                start[0] = points[i].x;
                start[1] = points[i].y;
                start[2] = init_angle[j];        // 初始角度
                goal[0] = points[i + 1].x;
                goal[1] = points[i + 1].y;
                goal[2] = atan2(points[i + 2].y - points[i + 1].y, points[i + 2].x - points[i + 1].x);
            }
            else
            {
                start[0] = points[i].x;
                start[1] = points[i].y;
                start[2] = atan2(points[i + 1].y - points[i].y, points[i + 1].x - points[i].x);
                goal[0] = points[i + 1].x;
                goal[1] = points[i + 1].y;
                goal[2] = atan2(points[i + 2].y - points[i + 1].y, points[i + 2].x - points[i + 1].x);
            }
            

            // 设置为半径可变
            double dist = hypot(goal[0] - start[0], goal[1] - start[1]);
            double max_r = dist / 9;
            if (max_r >= 1 / max_curv)
                max_curv = 1 / max_r;
            
            // PathGen(start, goal, max_curv, step);
            
            // 碰撞检测
            collision_flag = PathGen_ChkCollision(start, goal, max_curv, step, poly, len, seg_counts, exp_l, exp_r);
            printf("final:%d\n", collision_flag);
            if (collision_flag == 0)
            {
                PathGen(start, goal, max_curv, step, filename_out);
            }
        }

        max_curv = 0.25;

        // 最后一段路径
        printf("The last rrt segment.\n");
        double start[3], goal[3];
        start[0] = points[count - 2].x;
        start[1] = points[count - 2].y;
        start[2] = atan2(points[count - 1].y - points[count - 2].y, points[count - 1].x - points[count - 2].x);
        goal[0] = points[count - 1].x;
        goal[1] = points[count - 1].y;
        goal[2] = final_angle[j];

        // 设置为半径可变
        double dist = hypot(goal[0] - start[0], goal[1] - start[1]);
        double max_r = dist / 9;
        if (max_r >= 1 / max_curv)
            max_curv = 1 / max_r;

        // PathGen(start, goal, max_curv, step);
        collision_flag = PathGen_ChkCollision(start, goal, max_curv, step, poly, len, seg_counts, exp_l, exp_r);
        printf("final:%d\n", collision_flag);
        if (collision_flag == 0)
        {
            PathGen(start, goal, max_curv, step, filename_out);
        }
        count = 0;
    }
    fclose(new);

    return 0;
}
