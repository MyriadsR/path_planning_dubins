#include <rrt_planner.h>
#include <collaboration.h>

int main()
{
    // rrt全局路径搜索
    srand(time(NULL)); // 让每次开始生成的随机点都不同
    Node start[3] = {{0, 0, NULL, 0},
                     {0, 50, NULL, 0},
                     {0, 100, NULL, 0}}; // 起点;

    Node goal[3] = {{100, 20, NULL, 10000},
                    {100, 50, NULL, 10000},
                    {100, 80, NULL, 10000}}; // 目标点cost设置为较大的值

    // 障碍物信息
    double poly[6][MAX_VERTICES][2];
    memset(poly, 0, sizeof(poly));        
    int seg_counts[6] = {4, 4, 4, 4, 4, 4};     // 每个障碍物对应边数
    int len = sizeof(seg_counts)/sizeof(seg_counts[0]); 
    double max_curv = 0.25;     // 最大曲率，即最小转弯半径
    double step_rrt = 25;           // rrt搜索步长
    double angle = 80 * M_PI / 180;     // 节点之间角度约束

    // 读取障碍物
    FILE *obs_file;
    obs_file = fopen("../record/obs.txt", "r");
    int obs_num = 6;    // 障碍物数量
    for (size_t i = 0; i < obs_num; i++)
    {
        for (size_t j = 0; j < 5; j++)
        {
            fscanf(obs_file, "%lf %lf", &poly[i][j][0], &poly[i][j][1]);
        }
    }

    // 随机点采样范围
    int xa = 0, xb = 100, ya = 0, yb = 100;

    // 每对路径进行采样搜索
    for (size_t i = 0; i < sizeof(start) / sizeof(start[0]); i++)
    {
        double exp_left = 2.5 / max_curv; // 最大间距，一般设置为 2 * r
        double exp_left_min = 0;          // 最小间距，一般设置为 r
        double exp_right = 2;
        int find_flag = 0;
        char filename[50];
        sprintf(filename, "../record/output%d.txt", i);     // 采样点输出路径
        // 找5次，找不到逐渐递减exp_left
        for (size_t k = 0; k < (exp_left - exp_left_min); k++)
        {
            int flag = 0;
            for (size_t j = 0; j < 5; j++)
            {
                srand(time(NULL)); // 让每次开始生成的随机点都不同

                printf("The %d loop.", j);
                if (rrt_star_geo(start[i], goal[i], poly, len, seg_counts, exp_left, exp_right, filename, step_rrt, xa, xb, ya, yb, angle))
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
            printf("Can't find path!\n");
            break;
        }
    }



    // Dubins曲线局部路径平滑
    int file_num = 3;       // 对应几个飞行器
    double init_angle[3] = {0, 0.0, 0};       // 每个飞行器对应的初始角度
    double final_angle[3] = {7 * M_PI / 4, M_PI / 4, M_PI / 4};       // 每个飞行器对应的目标角度
    int num_dubins = 1000;         // 节点最大数目
    int count = 0;                  // 插值点数计数
    double step_simulation = 0.01;
    Point points[num_dubins];

    // Dubins左右扩展系数
    double exp_l = 1;
    double exp_r = 1;

    // 读取rrt数据并将数据反转
    FILE *old, *new;
    for (size_t i = 0; i < file_num; i++)
    {
        char filename_old[50];
        char filename_new[50];
        sprintf(filename_old, "../record/output%d.txt", i);
        sprintf(filename_new, "../record/output_reverse%d.txt", i);
        old = fopen(filename_old, "r");
        new = fopen(filename_new, "w");
        reverse(old, new);
    }
    fclose(old);
    fclose(new);

    // 将rrt数据用dubins曲线进行平滑处理
    for (size_t j = 0; j < file_num; j++)
    {
        char filename_out[50];
        char filename_in[50];
        sprintf(filename_out, "../record/output_rrt_dubins%d.txt", j);      // Dubins数据输出路径
        sprintf(filename_in, "../record/output_reverse%d.txt", j);

        // 删除原本文件
        if (remove(filename_out) == 0)
            printf("Removed %s.", filename_out);
        else
            perror("remove");

        new = fopen(filename_in, "r");

        // 读取文件内容到数组
        while (fscanf(new, "%lf %lf", &points[count].x, &points[count].y) == 2)
        {
            count++;
            if (count >= num_dubins)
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
            
            // 碰撞检测
            collision_flag = PathGen_ChkCollision(start, goal, max_curv, step_simulation, poly, len, seg_counts, exp_l, exp_r);
            printf("final:%d\n", collision_flag);
            if (collision_flag == 0)
            {
                PathGen(start, goal, max_curv, step_simulation, filename_out);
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

        collision_flag = PathGen_ChkCollision(start, goal, max_curv, step_simulation, poly, len, seg_counts, exp_l, exp_r);
        printf("final:%d\n", collision_flag);
        if (collision_flag == 0)
        {
            PathGen(start, goal, max_curv, step_simulation, filename_out);
        }
        count = 0;
    }
    fclose(new);



    // 采用增长策略进行增长
    int num_elon = 10000;
    int flag_longest = 0;           // 最长路径对应文件名
    double elon_step = 1;       // 增长步长
    double longest_length = 0;      // 最长路径对应长度
    double length[3];
    double points_elon[num_elon][3];
    memset(points_elon, 0, sizeof(points_elon));
    FILE *file;

    exp_l = 3, exp_r = 1;    // 左右余量扩展系数

    // 寻找最长路径
    for (size_t i = 0; i < file_num; i++)
    {
        char filename[50];
        sprintf(filename, "../record/output_rrt_dubins%d.txt", i);
        file = fopen(filename, "r");

        // 读取文件内容到数组
        // double类型对应lf
        while (fscanf(file, "%lf %lf %lf", &points_elon[count][0], &points_elon[count][1], &points_elon[count][2]) == 3)
        {
            count++;
            if (count >= num_elon)
                break; // 防止数组越界
        }
        length[i] = cal_length(points_elon, count - 2);
        // length[i] = temp_length;
        count = 0;

        if (length[i] > longest_length)
        {
            longest_length = length[i];
            flag_longest = i;
        }
    }
    printf("Longest length:%.4f  The %d file\n", longest_length, flag_longest);

    // 根据最长路径对其他路径进行增长
    for (size_t i = 0; i < file_num; i++)
    {
        char filename[50];
        char filename_out[50];
        sprintf(filename, "../record/output_reverse%d.txt", i);
        sprintf(filename_out, "../record/rrt_elongation%d.txt", i);     // 增长数据点输出路径
        file = fopen(filename, "r");

        // 删除原本文件
        if (remove(filename_out) == 0)
            printf("Removed %s.\n", filename_out);
        else
            perror("remove");

        // 读取文件内容到数组
        // double类型对应lf
        while (fscanf(file, "%lf %lf", &points_elon[count][0], &points_elon[count][1]) == 2)
        {
            count++;
            if (count >= num_elon)
                break; // 防止数组越界
        }

        double tole[count - 1];
        int max_elon_num = 0;
        double max_elon = 0;

        // 计算能最大增长的数量
        for (size_t j = 0; j < count - 2; j++)
        {
            max_curv = 0.25;
            if (j == 0)
            {
                points_elon[j][2] = init_angle[i];
                points_elon[j + 1][2] = atan2(points_elon[j + 2][1] - points_elon[j + 1][1], points_elon[j + 2][0] - points_elon[j + 1][0]);
            }
            else
            {
                points_elon[j][2] = atan2(points_elon[j + 1][1] - points_elon[j][1], points_elon[j + 1][0] - points_elon[j][0]);
                points_elon[j + 1][2] = atan2(points_elon[j + 2][1] - points_elon[j + 1][1], points_elon[j + 2][0] - points_elon[j + 1][0]);
            }

            // 设置为半径可变
            double dist = hypot(points_elon[j + 1][0] - points_elon[j][0], points_elon[j + 1][1] - points_elon[j][1]);
            double max_r = dist / 9;
            if (max_r >= 1 / max_curv)
                max_curv = 1 / max_r;

            double elongation = (longest_length - length[i]) / (count - 2);
            int elon_type = elong_judge(points_elon[j], points_elon[j + 1], max_curv);

            tole[j] = tolerance_elongation(elon_type, points_elon[j], points_elon[j + 1], max_curv, step_simulation, poly, len, seg_counts, exp_l, exp_r, elongation + 3 / max_curv, elon_step);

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
            max_curv = 0.25;
            printf("The %d rrt segment.\n", j);
            if (j == 0)
            {
                points_elon[j][2] = init_angle[i];
                points_elon[j + 1][2] = atan2(points_elon[j + 2][1] - points_elon[j + 1][1], points_elon[j + 2][0] - points_elon[j + 1][0]);
            }
            else
            {
                points_elon[j][2] = atan2(points_elon[j + 1][1] - points_elon[j][1], points_elon[j + 1][0] - points_elon[j][0]);
                points_elon[j + 1][2] = atan2(points_elon[j + 2][1] - points_elon[j + 1][1], points_elon[j + 2][0] - points_elon[j + 1][0]);
            }

            // 设置为半径可变
            double dist = hypot(points_elon[j + 1][0] - points_elon[j][0], points_elon[j + 1][1] - points_elon[j][1]);
            double max_r = dist / 9;
            if (max_r >= 1 / max_curv)
                max_curv = 1 / max_r;

            // RRT*每段需要增长的长度
            double elongation = (longest_length - length[i]) / (count - 2);

            // 判断增长方向
            double line[2][2] = {{points_elon[j][0], points_elon[j][1]}, {points_elon[j + 1][0], points_elon[j + 1][1]}};
            elon_dir = judge_elong_dir(line, poly, len, seg_counts, 10 / max_curv);      // 这里最大扩展系数设为六倍半径

            // 增长原则：余量不够的按最大增长进行增长，其余的增长不够的用余量大的RRT*段补上
            // 如果所需增长量 > 最大增长量，则按最大增长量增长
            if (tole[j] < elongation)
            {
                Dubins_Elongation_Dir(points_elon[j], points_elon[j + 1], max_curv, step_simulation, tole[j] * max_curv, filename_out, elon_dir);
            }
            // 如果其余增长余量仍小于所需增长量，则按最大增长量进行增长
            else if (tole[j] < (longest_length - length[i] - max_elon) / (count - max_elon_num - 2))
            {
                Dubins_Elongation_Dir(points_elon[j], points_elon[j + 1], max_curv, step_simulation, tole[j] * max_curv, filename_out, elon_dir);
            }
            else
            {
                Dubins_Elongation_Dir(points_elon[j], points_elon[j + 1], max_curv, step_simulation, (longest_length - length[i] - max_elon) / (count - max_elon_num - 2) * max_curv, filename_out, elon_dir);
            }
        }

        double max_curv = 0.25;
        // 最后一段路径
        printf("The last rrt segment.\n");
        double start[3], goal[3];
        start[0] = points_elon[count - 2][0];
        start[1] = points_elon[count - 2][1];
        start[2] = atan2(points_elon[count - 1][1] - points_elon[count - 2][1], points_elon[count - 1][0] - points_elon[count - 2][0]);
        goal[0] = points_elon[count - 1][0];
        goal[1] = points_elon[count - 1][1];
        goal[2] = final_angle[i];

        // 设置为半径可变
        double dist = hypot(goal[0] - start[0], goal[1] - start[1]);
        double max_r = dist / 9;
        if (max_r >= 1 / max_curv)
            max_curv = 1 / max_r;

        PathGen(start, goal, max_curv, step_simulation, filename_out);

        count = 0;
    }
}