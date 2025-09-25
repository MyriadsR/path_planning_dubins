#include <chk_collision.h>

int main()
{
    double points1[MAX_POINTS][3], points2[MAX_POINTS][3];
    memset(points1, 0.0, sizeof(points1));
    memset(points2, 0.0, sizeof(points2));

    FILE *file1, *file2;
    file1 = fopen("../../collaboration/bin/rrt_elongation1.txt", "r");
    file2 = fopen("../../collaboration/bin/rrt_elongation2.txt", "r");
    int count1 = 0;
    int count2 = 0;

    // 读取文件内容到数组
    while (fscanf(file1, "%lf %lf %lf", &points1[count1][0], &points1[count1][1], &points1[count1][2]) == 3)
    {
        count1++;
        if (count1 >= MAX_POINTS)
        {
            printf("Exceeding the maximum range!\n");
            break; // 防止数组越界
        }
    }
    fclose(file1);

    // 读取文件内容到数组
    while (fscanf(file2, "%lf %lf %lf", &points2[count2][0], &points2[count2][1], &points2[count2][2]) == 3)
    {
        count2++;
        if (count2 >= MAX_POINTS)
        {
            printf("Exceeding the maximum range!\n");
            break; // 防止数组越界
        }
    }
    fclose(file2);

    int num = count1 > count2 ? count2 : count1;

    // 删除原本文件
    if (remove("../bin/cross_point.txt") == 0)
        printf("Removed %s.", "cross_point.txt");
    else
        perror("remove fail");

    chk_safe_cross(points1, points2, num, 5);

    return 0;
}

