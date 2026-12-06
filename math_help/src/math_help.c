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
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief 对2pi进行模运算
 * @author xzr 2025-01-04 
 * @param theta 输入的角度
 * @return 输出求模后的角度
*/
double mod2pi(double theta)
{
    if (!isfinite(theta)) return NAN;
    double angle = fmod(theta, 2 * M_PI);
    if (angle < 0) angle += 2 * M_PI;
    return angle >= 2 * M_PI || angle == 0 ? 0 : angle;
}

/**
 * @brief 限制角度在±pi之间
 * @author xzr 2025-01-04 
 * @param theta 输入角度
 * @return 限制后的角度
*/
double pi2pi(double theta)
{
    if (!isfinite(theta)) return NAN;
    double angle = remainder(theta, 2 * M_PI);
    return angle <= -M_PI ? M_PI : angle;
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
    if (!arr || !len) return NULL;
    *len = -1;
    for (int i = 0; i < n; ++i) {
        if (fabs(arr[i] - target) <= 1e-12) {
            *len = i;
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
    if (!matrix1 || !matrix2 || !result || matrix1_row <= 0 ||
        matrix2_column <= 0 || same <= 0) return;
    size_t rows = matrix1_row, cols = matrix2_column, inner = same;
    if (rows > SIZE_MAX / sizeof(double) / cols ||
        rows > SIZE_MAX / sizeof(double) / inner ||
        inner > SIZE_MAX / sizeof(double) / cols) return;
    size_t bytes = rows * cols * sizeof(double);
    uintptr_t dst = (uintptr_t)result, a = (uintptr_t)matrix1, b = (uintptr_t)matrix2;
    int overlap = (dst >= a ? dst - a < rows * inner * sizeof(double) : a - dst < bytes) ||
                  (dst >= b ? dst - b < inner * cols * sizeof(double) : b - dst < bytes);
    double *out = overlap ? malloc(bytes) : result;
    if (!out) return;
    for (size_t i = 0; i < rows; ++i) {
        for (size_t j = 0; j < cols; ++j) {
            double v = 0;
            for (size_t k = 0; k < inner; ++k)
                v += matrix1[i * inner + k] * matrix2[k * cols + j];
            out[i * cols + j] = v;
        }
    }
    if (overlap) {
        memcpy(result, out, bytes);
        free(out);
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
    if (magnitude < 1e-12) {
        per_vec[0] = per_vec[1] = 0;
        return;
    }
    per_vec[0] = per_vec[0] / magnitude;
    per_vec[1] = per_vec[1] / magnitude;
}

/**
 * @brief 将存储的坐标数组反过来
 * @author xzr 2025-01-16 
 * @param old 原来的文件
 * @param dst 新存储的文件
*/
int reverse(FILE *old, FILE *dst)
{
    if (!old || !dst) return 0;
    Point *points = NULL, pt = {0};
    size_t capacity = 0, count = 0;
    int fields;
    while ((fields = fscanf(old, "%lf %lf", &pt.x, &pt.y)) == 2) {
        if (count == capacity) {
            if (capacity > SIZE_MAX / sizeof(Point) / 2) break;
            size_t next = capacity ? 2 * capacity : 128;
            Point *buffer = realloc(points, next * sizeof(*points));
            if (!buffer) break;
            points = buffer;
            capacity = next;
        }
        points[count++] = pt;
    }
    int ok = fields == EOF && !ferror(old);
    while (ok && count) {
        pt = points[--count];
        ok = fprintf(dst, "%.17g %.17g\n", pt.x, pt.y) >= 0;
    }
    free(points);
    return ok;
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
    for (int i = 0; i < n; i++)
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
    for (int i = 0; i < len; i++)
    {
        temp = hypot(a[i + 1][0] - a[i][0], a[i + 1][1] - a[i][1]);
        length += temp;
    }
    return length;
}

int read_points(const char *filename, int columns, double (**points)[3])
{
    if (!filename || !points || (columns != 2 && columns != 3)) return -1;
    *points = NULL;
    FILE *file = fopen(filename,"r");
    if (!file) return -1;
    int count = 0, capacity = 0, fields;
    double row[3] = {0};
    for (;;) {
        fields = columns == 3 ? fscanf(file,"%lf %lf %lf",row,row+1,row+2) :
                                fscanf(file,"%lf %lf",row,row+1);
        if (fields != columns || !isfinite(row[0]) || !isfinite(row[1]) || !isfinite(row[2])) break;
        if (count == capacity) {
            if (capacity > INT_MAX/2) break;
            int next = capacity ? 2*capacity : 128;
            if ((size_t)next > SIZE_MAX/sizeof(**points)) break;
            void *buffer = realloc(*points,(size_t)next*sizeof(**points));
            if (!buffer) break;
            *points = buffer;
            capacity = next;
        }
        memcpy((*points)[count++],row,sizeof(row));
    }
    int valid = fields == EOF && !ferror(file);
    if (fclose(file) || !valid) {
        free(*points);
        *points = NULL;
        return -1;
    }
    return count;
}
