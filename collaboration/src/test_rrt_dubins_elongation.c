#include <dubins_curve.h>
#include <math_help.h>
#include <collaboration.h>

int main()
{
    // 读取rrt_dubins数据,并找到最长的路径
    FILE *file;
    int file_num = 3;       // 文件数量
    double init_angle[3] = {M_PI / 4, 0.0, 7 * M_PI / 4};       // 每个飞行器对应的初始角度
    double final_angle[3] = {7 * M_PI / 4, 0.0, M_PI / 4};       // 每个飞行器对应的目标角度
    int num = 10000;
    int flag = 0;           // 最长路径对应文件名
    int count = 0;          // 插值点数计数
    double step = 0.01;
    double elon_step = 1;   // 增长步长
    double longest_length = 0;
    double length[3];
    double points[num][3];
    memset(points, 0, sizeof(points));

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
    int seg_counts[6] = {4, 4, 4, 4, 4, 4};
    double exp_l = 3, exp_r = 1;
    int len = sizeof(seg_counts) / sizeof(seg_counts[0]);

    // 寻找最长路径
    for (size_t i = 0; i < file_num; i++)
    {
        char filename[50];
        sprintf(filename, "../../dubins_curve/bin/output_rrt_dubins%d.txt", i);
        file = fopen(filename, "r");

        // 读取文件内容到数组
        // double类型对应lf
        while (fscanf(file, "%lf %lf %lf", &points[count][0], &points[count][1], &points[count][2]) == 3)
        {
            count++;
            if (count >= num)
                break; // 防止数组越界
        }
        length[i] = cal_length(points, count - 2);
        // length[i] = temp_length;
        count = 0;

        if (length[i] > longest_length)
        {
            longest_length = length[i];
            flag = i;
        }
    }
    printf("Longest length:%.4f  The %d file\n", longest_length, flag);

    // 根据最长路径对其他路径进行增长
    for (size_t i = 0; i < file_num; i++)
    {
        char filename[50];
        char filename_out[50];
        sprintf(filename, "../../dubins_curve/bin/output_reverse%d.txt", i);
        sprintf(filename_out, "../../collaboration/bin/rrt_elongation%d.txt", i);
        file = fopen(filename, "r");

        // 删除原本文件
        if (remove(filename_out) == 0)
            printf("Removed %s.\n", filename_out);
        else
            perror("remove");

        // 读取文件内容到数组
        // double类型对应lf
        while (fscanf(file, "%lf %lf", &points[count][0], &points[count][1]) == 2)
        {
            count++;
            if (count >= num)
                break; // 防止数组越界
        }

        double tole[count - 1];
        int max_elon_num = 0;
        double max_elon = 0;

        // 计算能最大增长的数量
        for (size_t j = 0; j < count - 2; j++)
        {
            double max_curv = 0.25;
            if (j == 0)
            {
                points[j][2] = init_angle[i];
                points[j + 1][2] = atan2(points[j + 2][1] - points[j + 1][1], points[j + 2][0] - points[j + 1][0]);
            }
            else
            {
                points[j][2] = atan2(points[j + 1][1] - points[j][1], points[j + 1][0] - points[j][0]);
                points[j + 1][2] = atan2(points[j + 2][1] - points[j + 1][1], points[j + 2][0] - points[j + 1][0]);
            }

            // 设置为半径可变
            double dist = hypot(points[j + 1][0] - points[j][0], points[j + 1][1] - points[j][1]);
            double max_r = dist / 9;
            if (max_r >= 1 / max_curv)
                max_curv = 1 / max_r;

            double elongation = (longest_length - length[i]) / (count - 2);
            int elon_type = elong_judge(points[j], points[j + 1], max_curv);

            tole[j] = tolerance_elongation(elon_type, points[j], points[j + 1], max_curv, step, poly, len, seg_counts, exp_l, exp_r, elongation + 3 / max_curv, elon_step);

            if (tole[j] < elongation)
            {
                max_elon_num += 1;
                max_elon += tole[j];
            }
        }

        // 能最大增长的按最大增长，剩余长度进行平均分配
        for (size_t j = 0; j < count - 2; j++)
        {
            int elon_dir = 2;   // 增长方向
            double max_curv = 0.25;
            printf("The %d rrt segment.\n", j);
            if (j == 0)
            {
                points[j][2] = init_angle[i];
                points[j + 1][2] = atan2(points[j + 2][1] - points[j + 1][1], points[j + 2][0] - points[j + 1][0]);
            }
            else
            {
                points[j][2] = atan2(points[j + 1][1] - points[j][1], points[j + 1][0] - points[j][0]);
                points[j + 1][2] = atan2(points[j + 2][1] - points[j + 1][1], points[j + 2][0] - points[j + 1][0]);
            }

            // 设置为半径可变
            double dist = hypot(points[j + 1][0] - points[j][0], points[j + 1][1] - points[j][1]);
            double max_r = dist / 9;
            if (max_r >= 1 / max_curv)
                max_curv = 1 / max_r;

            // RRT*每段需要增长的长度
            double elongation = (longest_length - length[i]) / (count - 2);

            // 判断增长方向
            double line[2][2] = {{points[j][0], points[j][1]}, {points[j + 1][0], points[j + 1][1]}};
            elon_dir = judge_elong_dir(line, poly, len, seg_counts, 10 / max_curv);      // 这里最大扩展系数设为六倍半径

            // 增长原则：余量不够的按最大增长进行增长，其余的增长不够的用余量大的RRT*段补上
            // 如果所需增长量 > 最大增长量，则按最大增长量增长
            if (tole[j] < elongation)
            {
                Dubins_Elongation_Dir(points[j], points[j + 1], max_curv, step, tole[j] * max_curv, filename_out, elon_dir);
            }
            // 如果其余增长余量仍小于所需增长量，则按最大增长量进行增长
            else if (tole[j] < (longest_length - length[i] - max_elon) / (count - max_elon_num - 2))
            {
                Dubins_Elongation_Dir(points[j], points[j + 1], max_curv, step, tole[j] * max_curv, filename_out, elon_dir);
            }
            else
            {
                Dubins_Elongation_Dir(points[j], points[j + 1], max_curv, step, (longest_length - length[i] - max_elon) / (count - max_elon_num - 2) * max_curv, filename_out, elon_dir);
            }
        }

        double max_curv = 0.25;
        // 最后一段路径
        printf("The last rrt segment.\n");
        double start[3], goal[3];
        start[0] = points[count - 2][0];
        start[1] = points[count - 2][1];
        start[2] = atan2(points[count - 1][1] - points[count - 2][1], points[count - 1][0] - points[count - 2][0]);
        goal[0] = points[count - 1][0];
        goal[1] = points[count - 1][1];
        goal[2] = final_angle[i];

        // 设置为半径可变
        double dist = hypot(goal[0] - start[0], goal[1] - start[1]);
        double max_r = dist / 9;
        if (max_r >= 1 / max_curv)
            max_curv = 1 / max_r;

        PathGen(start, goal, max_curv, step, filename_out);

        count = 0;
    }
}

// int main()
// {
//     // 读取rrt_dubins数据,并找到最长的路径
//     FILE *file;
//     int file_num = 1;       // 文件数量
//     int num = 10000;
//     int flag = 0;           // 最长路径对应文件名
//     int count = 0;          // 插值点数计数
//     double step = 0.01;
//     double elon_step = 1;   // 增长步长
//     double longest_length = 0;
//     double length[1];
//     double points[num][3];
//     memset(points, 0, sizeof(points));

//     double poly[6][MAX_VERTICES][2];

//     // 读取障碍物
//     FILE *obs_file;
//     obs_file = fopen("../../sample_planning/bin/obs.txt", "r");
//     int obs_num = 6;

//     for (size_t i = 0; i < obs_num; i++)
//     {
//         for (size_t j = 0; j < 5; j++)
//         {
//             fscanf(obs_file, "%lf %lf", &poly[i][j][0], &poly[i][j][1]);
//         }
//     }
//     int seg_counts[6] = {4, 4, 4, 4, 4, 4};
//     double exp_l = 1, exp_r = 1;
//     int len = sizeof(seg_counts) / sizeof(seg_counts[0]);

//     // 根据最长路径对其他路径进行增长
//     for (size_t i = 0; i < file_num; i++)
//     {
//         char filename[50];
//         char filename_out[50];
//         sprintf(filename, "../../dubins_curve/bin/output_reverse%d.txt", i);
//         sprintf(filename_out, "../../collaboration/bin/rrt_elongation%d.txt", i);
//         file = fopen(filename, "r");

//         // 删除原本文件
//         if (remove(filename_out) == 0)
//             printf("Removed %s.\n", filename_out);
//         else
//             perror("remove");

//         // 读取文件内容到数组
//         // double类型对应lf
//         while (fscanf(file, "%lf %lf", &points[count][0], &points[count][1]) == 2)
//         {
//             count++;
//             if (count >= num)
//                 break; // 防止数组越界
//         }

//         double tole[count - 1];
//         int max_elon_num = 0;
//         double max_elon = 0;

//         // 计算能最大增长的数量
//         for (size_t j = 0; j < count - 2; j++)
//         {
//             double max_curv = 0.25;
//             points[j][2] = atan2(points[j + 1][1] - points[j][1], points[j + 1][0] - points[j][0]);
//             points[j + 1][2] = atan2(points[j + 2][1] - points[j + 1][1], points[j + 2][0] - points[j + 1][0]);

//             // 设置为半径可变
//             double dist = hypot(points[j + 1][0] - points[j][0], points[j + 1][1] - points[j][1]);
//             double max_r = dist / 9;
//             if (max_r >= 1 / max_curv)
//                 max_curv = 1 / max_r;

//             double elongation = 10;
//             int elon_type = elong_judge(points[j], points[j + 1], max_curv);

//             tole[j] = tolerance_elongation(elon_type, points[j], points[j + 1], max_curv, step, poly, len, seg_counts, exp_l, exp_r, elongation + 2 / max_curv, elon_step);

//             if (tole[j] < elongation)
//             {
//                 max_elon_num += 1;
//                 max_elon += tole[j];
//             }
//         }

//         // 能最大增长的按最大增长，剩余长度进行平均分配
//         for (size_t j = 0; j < count - 2; j++)
//         {
//             double max_curv = 0.25;
//             printf("The %d rrt segment.\n", j);
//             points[j][2] = atan2(points[j + 1][1] - points[j][1], points[j + 1][0] - points[j][0]);
//             points[j + 1][2] = atan2(points[j + 2][1] - points[j + 1][1], points[j + 2][0] - points[j + 1][0]);

//             // 设置为半径可变
//             double dist = hypot(points[j + 1][0] - points[j][0], points[j + 1][1] - points[j][1]);
//             double max_r = dist / 9;
//             if (max_r >= 1 / max_curv)
//                 max_curv = 1 / max_r;

//             // RRT*每段需要增长的长度
//             double elongation = 10;

//             // 增长原则：余量不够的按最大增长进行增长，其余的增长不够的用余量大的RRT*段补上
//             // 如果所需增长量 > 最大增长量，则按最大增长量增长
//             if (tole[j] < elongation)
//             {
//                 Dubins_Elongation(points[j], points[j + 1], max_curv, step, tole[j] * max_curv, filename_out);
//                 continue;
//             }
//             // 如果其余增长余量仍小于所需增长量，则按最大增长量进行增长
//             else if (tole[j] < (longest_length - length[i] - max_elon) / (count - max_elon_num - 2))
//             {
//                 Dubins_Elongation(points[j], points[j + 1], max_curv, step, tole[j] * max_curv, filename_out);
//             } 
//             else
//             {
//                 Dubins_Elongation(points[j], points[j + 1], max_curv, step, elongation * max_curv, filename_out);
//             }
//         }

//         double max_curv = 0.25;
//         // 最后一段路径
//         printf("The last rrt segment.\n");
//         double start[3], goal[3];
//         start[0] = points[count - 2][0];
//         start[1] = points[count - 2][1];
//         start[2] = atan2(points[count - 1][1] - points[count - 2][1], points[count - 1][0] - points[count - 2][0]);
//         goal[0] = points[count - 1][0];
//         goal[1] = points[count - 1][1];
//         goal[2] = 0;

//         // 设置为半径可变
//         double dist = hypot(goal[0] - start[0], goal[1] - start[1]);
//         double max_r = dist / 9;
//         if (max_r >= 1 / max_curv)
//             max_curv = 1 / max_r;

//         PathGen(start, goal, max_curv, step, filename_out);

//         count = 0;
//     }
// }