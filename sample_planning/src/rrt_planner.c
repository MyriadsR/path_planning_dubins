/**
* *********************************************************
*
* @file: rrt_planner.c
* @brief: RRT路径搜索算法
* @author: xzr
* @date: 2025-01-14
*
* Copyright (c) 2025, xzr.
* All rights reserved.
*
* --------------------------------------------------------
*
* ********************************************************
*/
#include <rrt_planner.h>

/**
 * @brief 判断节点是否出界
 * @author xzr 2025-01-14 
 * @param x x坐标
 * @param y y坐标
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return 1:出界 0:没出界
*/
int is_within_bounds(double x, double y, double xa, double xb, double ya, double yb) 
{
    return (x >= xa && x <= xb && y >= ya && y <= yb);
}


/**
 * @brief 随机生成一个点，满足边界要求
 * @author xzr 2025-01-14 
 * @param xa x起点
 * @param xb x终点
 * @param ya y起点
 * @param yb y终点
 * @return 随机生成的点
*/
Node random_sample(int xa, int xb, int ya, int yb) 
{
    Node n;
    n.x = (double)(rand() % (xb - xa + 1) + xa);
    n.y = (double)(rand() % (yb - ya + 1) + ya);
    n.parent = NULL;
    n.cost = 0;
    return n;
}

/**
 * @brief 找到距离随机点最近的节点
 * @author xzr 2025-01-14 
 * @param tree 已有的生成树 
 * @param node_count 树中的节点数 
 * @param target 目标的节点 
 * @return 指向最近节点的指针
*/
Node* nearest_node(Node* tree, int node_count, Node target)
{
    Node* nearest = &tree[0];
    
    // 欧几里得距离
    double min_dist = hypot(tree[0].x - target.x, tree[0].y - target.y);

    for (int i = 1; i < node_count; i++)
    {
        double dist = hypot(tree[i].x - target.x, tree[i].y - target.y);
        if (dist < min_dist)
        {
            min_dist = dist;
            nearest = &tree[i];
        }
    }

    return nearest;
}

/**
 * @brief 沿随机采样点方向延伸一个节点
 * @author xzr 2025-01-14 
 * @param nearest 最近节点的指针
 * @param target 随机采样的目标点
 * @param step 节点延伸步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return 返回延伸的节点
*/
Node steer(Node* nearest, Node target, double step, double xa, double xb, double ya, double yb)
{
    Node new_node;
    double theta = atan2(target.y - nearest->y, target.x - nearest->x);

    new_node.x = nearest->x + step * cos(theta);
    new_node.y = nearest->y + step * sin(theta);
    new_node.parent = nearest;
    new_node.cost = nearest->cost + hypot(new_node.x - nearest->x, new_node.y - nearest->y);

    // 如果新节点超出边界则返回最近的节点
    if (!is_within_bounds(new_node.x, new_node.y, xa, xb, ya, yb)) 
    {
        new_node.x = nearest->x;
        new_node.y = nearest->y;
    }

    return new_node;
}

/**
 * @brief 由tree得到路径，将有关节点输出为output.txt文件，注意是反向回溯路径
 * @author xzr 2025-01-14 
 * @param goal_node 目标节点
 * @param filename 要写入的文件名
*/
void get_path(Node* goal_node, const char *filename) 
{
    Node* current = goal_node;

    FILE *file;
    file = fopen(filename, "w"); // 打开文件用于写入
    int count = 0;
    while (current != NULL) 
    {
        fprintf(file, "%f %f\n", current->x, current->y);
        current = current->parent;
        count++;
    }
    fclose(file); 
}

/**
 * @brief rrt算法，将生成的路径输出到output.txt
 * @author xzr 2025-01-14 
 * @param start 起始节点
 * @param goal 目标节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
 * @param filename 写入数据文件名
 * @param step 节点间步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return TRUE(1)找到路径 or FALSE(0)没找到路径
*/
int rrt(Node start, Node goal, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], 
        double exp, const char *filename, double step, int xa, int xb, int ya, int yb)
{
    Node tree[MAX_NODES];
    int node_count = 0;
    

    // 初始化起点
    tree[node_count++] = start;

    while (node_count < MAX_NODES) 
    {
        // 生成一个随机采样点
        Node rand_point = random_sample(xa, xb, ya, yb);

        // 找到最近的节点
        Node* nearest = nearest_node(tree, node_count, rand_point);
        
        // 延伸到新节点
        Node new_node = steer(nearest, rand_point, step, xa, xb, ya, yb);

        // 检查new_node是否已经添加
        int sig = 0;
        for (size_t i = 0; i < node_count; i++)
        {
            if ((abs(tree[i].x - new_node.x) < 1e-1) && (abs(tree[i].y - new_node.y) < 1e-1))
                sig++;
        }
        if (sig != 0)
            continue;
        
        // 检查是否有碰撞
        double line[2][2] = {{nearest->x, nearest->y}, {new_node.x, new_node.y}};
        if (chk_line_exp_collision(line, poly, shape_count, seg_counts, exp))
            continue;

        // 如果新节点有效，添加到节点列表
        if (is_within_bounds(new_node.x, new_node.y, xa, xb, ya, yb)) 
        {
            tree[node_count++] = new_node;

            // 检查是否到达目标
            if (hypot(new_node.x - goal.x, new_node.y - goal.y) < step) 
            {
                // 检查最后一个节点到目标之间是否还有障碍物
                double line[2][2] = {{new_node.x, new_node.y}, {goal.x, goal.y}};
                if (chk_line_exp_collision(line, poly, shape_count, seg_counts, exp))
                    continue;
                
                tree[node_count] = goal;
                tree[node_count].parent = &tree[node_count - 1];
                printf("target arrived!\n");

                get_path(&tree[node_count], filename);
                return 1;
            }
        }
    }
    printf("can't find path!\n");
    return 0;
}


