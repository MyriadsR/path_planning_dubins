#include <math_help.h>
#include <stdio.h>

int main()
{
    double theta = M_PI / 4;
    double result1 = mod2pi(theta);
    double result2 = pi2pi(theta);
    double tt[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    double* ptr1;
    int len;
    ptr1 = find(tt, 10, 5.0, &len);
    printf("%f\n", result1);
    printf("%f\n", result2);
    printf("%f\n", *ptr1);
    printf("%d\n", len);

    printf("Rotation Test.\n");
    double R[3][3] = {{cos(theta), -sin(theta), 0},
                    {sin(theta), cos(theta), 0},
                    {0, 0, 1}};
    double init_pose[3][3] = {{0, 1, 1},
                            {0, 0, 1},
                            {1, 1, 1}};
    // 计算数组行数
    int matrix1_row = sizeof(R)/sizeof(R[0]);
    // 计算数组列数
    int matrix2_column = sizeof(init_pose[0])/sizeof(init_pose[0][0]);
    int same = sizeof(R[0])/sizeof(R[0][0]);
    double rotate_pose[matrix1_row][matrix2_column];
    MatrixMulti(&R[0][0], &init_pose[0][0], matrix1_row, matrix2_column, same, &rotate_pose[0][0]);
    for (int i = 0; i < matrix1_row; i++)
    {
        // 两种方法都可以
        // for (int j = 0; j < matrix2_column; j++)
        //     printf("%f ", *(&rotate_pose[0][0] + i * matrix2_column + j));
        // printf("\n");
        
        for (int j = 0; j < matrix2_column; j++)
            printf("%f ", rotate_pose[i][j]);
        printf("\n");
    }

    return 0;
};