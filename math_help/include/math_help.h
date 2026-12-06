/**
* *********************************************************
*
* @file: math_help.h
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

#ifndef MATH_HELP_H_
#define MATH_HELP_H_
#pragma once

#include <math.h>
#include <limits.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 定义一个point
typedef struct 
{
    double x;
    double y;
    double yaw;
} Point;

/**
 * @brief 对2pi进行模运算
 * @author xzr 2025-01-04 
 * @param theta 输入的角度
 * @return 输出求模后的角度
*/
double mod2pi(double theta);

/**
 * @brief 限制角度在±pi之间
 * @author xzr 2025-01-04 
 * @param theta 输入角度
 * @return 限制后的角度
*/
double pi2pi(double theta);

/**
 * @brief find函数
 * @author xzr 2025-01-05 
 * @param arr 数组初始指针位置
 * @param n 数组长度
 * @param target 目标数
 * @param len 从数组开始到目标数的长度
 * @return 目标数的地址
*/
double* find(double* arr, int n, double target, int* len);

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
void MatrixMulti(double* matrix1, double* matrix2, int matrix1_row, int matrix2_column, int same, double* result);

/**
 * @brief 计算两个向量的行列式
 * @author xzr 2025-01-12 
 * @param vector1 第一个向量
 * @param vector2 第二个向量
 * @param det_vector 两个向量的行列式
*/
void det(double vector1[], double vector2[], double* det_vector);

/**
 * @brief 计算直线垂直的向量
 * @author xzr 2025-01-13 
 * @param line 直线坐标
 * @param per_vec 与直线垂直的向量
*/
void compute_perpendicular_vector(double line[2][2], double per_vec[2]);

/**
 * @brief 将存储的坐标数组反过来
 * @author xzr 2025-01-16 
 * @param old 原来的文件
 * @param dst 新存储的文件
*/
/* Both streams remain owned by the caller. Returns 1 on success. */
int reverse(FILE *old, FILE *dst);

/**
 * @brief 交换两个数
 * @author xzr 2025-01-27 
 * @param a 第一个数的地址
 * @param b 第二个数的地址
*/
void swap(double* a, double* b);

/**
 * @brief 计算数组之和
 * @author xzr 2025-02-15 
 * @param arry 数组地址
 * @param n 数组大小
 * @return sum 总和
*/
double sum(double arry[], int n);

/**
 * @brief 计算总路径长度
 * @author xzr 2025-02-27 
 * @param a 需要计算长度的路径数组(x,y,yaw)
 * @param len 需要计算的路径数组长度,注意是数组总行数-1
 * @return 路径总长度
*/
double cal_length(const double a[][3], const int len);

/* Read two or three finite coordinates per point. Caller frees *points.
   Returns the point count, or -1 on a file, format or allocation error. */
int read_points(const char *filename, int columns, double (**points)[3]);

#endif