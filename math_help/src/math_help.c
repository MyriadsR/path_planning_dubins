/**
* *********************************************************
*
* @file: math_help.c
* @brief: math help function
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
#include <math_help.h>

/**
 * @brief 对2pi进行模运算
 * @author xzr 2025-01-04 
 * @param theta 输入的角度
 * @return 输出求模后的角度
*/
double mod2pi(double theta)
{
    return theta - 2.0 * M_PI * floor(theta / M_PI / 2.0);
}

/**
 * @brief 限制角度在±pi之间
 * @author xzr 2025-01-04 
 * @param theta 输入角度
 * @return 限制后的角度
*/
double pi2pi(double theta)
{
    while (theta > M_PI)
        theta -= 2.0 * M_PI;
    while (theta < -M_PI)
        theta += 2.0 * M_PI;
    return theta;
}

/**
 * @brief find函数
 * @author xzr 2025-01-05 
 * @param arr 数组初始指针位置
 * @param n 数组长度
 * @param target 目标数
 * @param len 从数组开始到目标数的长度
 * @return 目标数的地址
*/
double* find(double* arr, int n, double target, int* len)
{
    int i;
    for (i = 0; i < n; i++)
    {
        double* ptr = &arr[i];
        if (fabs((arr[i]) - target) <= 1e-20)
        {
            *len = i;       // 传递数组长度
            return &arr[i];
        }
    }
    return NULL;
}

/**
 * @brief 矩阵乘法
 * @author xzr 2025-01-05 
 * @param matrix1 乘法左边的矩阵第一个数的地址，如&matrix1[0][0]
 * @param matrix2 乘法右边的矩阵第一个数的地址，如&matrix2[0][0]
 * @param matrix1_row 乘法左边矩阵行
 * @param matrix2_column 乘法右边矩阵列
 * @param same 左边矩阵列或右边矩阵行
 * @param result 相乘后的矩阵
*/
void MatrixMulti(double* matrix1, double* matrix2, int matrix1_row, int matrix2_column, int same, double* result)
{
	
    double a[matrix1_row][same], b[same][matrix2_column];
    // 重新构造数组
    for (int i = 0; i < matrix1_row; i++)
    {
        for (int j = 0; j < same; j++)
           a[i][j] = *(matrix1 + i * same + j);
    }

    for (int i = 0; i < same; i++)
    {
        for (int j = 0; j < matrix2_column; j++)
        {
            b[i][j] = *(matrix2 + i * matrix2_column + j);
        }
    }

    // 矩阵相乘
    for (int i = 0; i < matrix1_row; i++)
	{
		for (int j = 0; j < matrix2_column; j++)
		{
			*(result + i * matrix2_column + j) = 0;
			for (int k = 0; k < same; k++)
            {
                *(result + i * matrix2_column + j) +=  a[i][k] * b[k][j];
            }
            // printf("%f\n", *(result + i * matrix2_column + j));
		}
	}
}

/**
 * @brief 计算两个向量的行列式
 * @author xzr 2025-01-12 
 * @param vector1 第一个向量
 * @param vector2 第二个向量
 * @param det_vector 两个向量的行列式
*/
void det(double vector1[], double vector2[], double* det_vector)
{
    *det_vector = vector1[0] * vector2[1] - vector1[1] * vector2[0];
}

/**
 * @brief 计算直线垂直的向量
 * @author xzr 2025-01-13 
 * @param line 直线坐标
 * @param per_vec 与直线垂直的向量
*/
void compute_perpendicular_vector(double line[2][2], double per_vec[2])
{
    double dx = line[1][0] - line[0][0];
    double dy = line[1][1] - line[0][1];

    // 计算垂直向量
    per_vec[0] = dy;
    per_vec[1] = -dx;

    // 归一化处理
    double magnitude = hypot(per_vec[0], per_vec[1]);
    per_vec[0] = per_vec[0] / magnitude;
    per_vec[1] = per_vec[1] / magnitude;
}

/**
 * @brief 将存储的坐标数组反过来
 * @author xzr 2025-01-16 
 * @param old 原来的文件
 * @param new 新存储的文件
*/
void reverse(FILE *old, FILE *new)
{
    int num = 1000;
    Point points[num];
    int count = 0;
    
    // 打开文件
    if (old == NULL) 
    {
        printf("无法打开文件。\n");
        return;
    }

    // 读取文件内容到数组
    while (fscanf(old, "%lf %lf", &points[count].x, &points[count].y) == 2) 
    {
        count++;
        if (count >= num) break; // 防止数组越界
    }
    fclose(old);

    if (new == NULL) 
    {
        printf("无法打开文件。\n");
        return;
    }
    
    for (int i = 0; i < count; i++)
        fprintf(new, "%lf %lf\n", points[count - 1 - i].x, points[count - 1 - i].y);
    fclose(new);
}

/**
 * @brief 交换两个数
 * @author xzr 2025-01-27 
 * @param a 第一个数的地址
 * @param b 第二个数的地址
*/
void swap(double* a, double* b)
{
    double temp;
    temp = *a;
    *a = *b;
    *b = temp;
}

/**
 * @brief 计算数组之和
 * @author xzr 2025-02-15 
 * @param arry 数组地址
 * @param n 数组大小
 * @return sum 总和
*/
double sum(double arry[], int n)
{
    double arr_sum = 0;
    for (size_t i = 0; i < n; i++)
    {
        arr_sum += arry[i];
    }
    return arr_sum;
}

/**
 * @brief 计算总路径长度
 * @author xzr 2025-02-27 
 * @param a 需要计算长度的路径数组(x,y,yaw)
 * @param len 需要计算的路径数组长度,注意是数组总行数-1
 * @return 路径总长度
*/
double cal_length(const double a[][3], const int len)
{
    double length = 0;
    double temp = 0;
    for (size_t i = 0; i < len; i++)
    {
        temp = hypot(a[i + 1][0] - a[i][0], a[i + 1][1] - a[i][1]);
        length += temp;
    }
    return length;
}
