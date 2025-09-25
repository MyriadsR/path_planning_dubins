/**
* *********************************************************
*
* @file: rrt_star_planner.c
* @brief: RRT*算法
* @author: xzr
* @date: 2025-02-06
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
 * @brief 在邻域内找到代价最小的节点
 * @author xzr 2025-02-06  
 * @param tree 已有的生成树
 * @param node_count 树中的节点数
 * @param new_node 新生成的节点
 * @return 邻域内代价最小节点的指针
*/
Node* nearest_in_neighborhood(Node* tree, int node_count, Node new_node)
{
    Node* best_node = &tree[0];
    double best_cost = new_node.cost;
    double r = 80 * sqrt(log(node_count) / node_count);                 // 半径选择动态变化，越到后面半径越小
    for (int i = 0; i < node_count; i++) 
    {
        double dist = hypot(tree[i].x - new_node.x, tree[i].y - new_node.y);
        if (dist < r)     // 在邻域范围内
        {
            double new_cost = tree[i].cost + dist;
            if (new_cost <= best_cost) 
            {
                best_cost = new_cost;
                best_node = &tree[i];
            }
        }
    }
    return best_node;
}

/**
 * @brief 重新布线，更新邻域内节点的父节点和路径代价
 * @author xzr 2025-02-06 
 * @param tree 已有生成树
 * @param node_count 树中的节点数
 * @param new_node 新生成的节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
*/
void rewire(Node* tree, int node_count, Node* new_node, 
            double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[], double exp)
{
    double r = 80 * sqrt(log(node_count) / node_count);                 // 半径选择动态变化，越到后面半径越小
    for (int i = 0; i < node_count; i++) 
    {
        // 检查是否在邻域内
        double dist = hypot(tree[i].x - new_node->x, tree[i].y - new_node->y);
        if (dist < r && (&tree[i] != new_node->parent)) // 修改，重新布线不包括新节点的父节点！！！！！！！！！！！！！！！
        {
            // 先进行碰撞检测
            double line[2][2] = {{new_node->x, new_node->y}, {tree[i].x, tree[i].y}};
            if (chk_line_exp_collision(line, poly, shape_count, seg_counts, exp))
                continue;

            // 检查是否通过新节点可以获得更低代价的路径
            double new_cost = new_node->cost + hypot(tree[i].x - new_node->x, tree[i].y - new_node->y);
            if (new_cost < tree[i].cost) 
            {
                tree[i].parent = new_node; // 更新父节点
                tree[i].cost = new_cost;   // 更新代价
            }
        }
    }
}

/**
 * @brief rrt*算法，将生成的路径输出到output.txt
 * @author xzr 2025-02-06 
 * @param start 起始节点
 * @param goal 目标节点
 * @param poly 多个多边形集合，是三维矩阵，1:多边形个数，2:顶点数+1，3:坐标维数
 * @param shape_count 多边形的个数
 * @param seg_counts 多边形边数的集合
 * @param exp 扩展系数
 * @param filename 写入数据的文件名称
 * @param step 节点间的步长
 * @param xa 随机生成坐标x起点
 * @param xb 随机生成坐标x终点
 * @param ya 随机生成坐标y起点
 * @param yb 随机生成坐标y终点
 * @return TRUE(1)找到路径 or FALSE(0)没找到路径
*/
int rrt_star(Node start, Node goal, double poly[][MAX_VERTICES][2], int shape_count, int seg_counts[],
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
        
        // 在邻域内找到代价最小的节点
        Node* best_parent = nearest_in_neighborhood(tree, node_count, new_node);

        // 检查是否有碰撞
        double line[2][2] = {{best_parent->x, best_parent->y}, {new_node.x, new_node.y}};
        if (chk_line_exp_collision(line, poly, shape_count, seg_counts, exp))
            continue;

        // 如果找到更优的父节点且没有发生碰撞，更新父节点
        if (best_parent != NULL) 
        {
            new_node.parent = best_parent;
            new_node.cost = best_parent->cost + hypot(new_node.x - best_parent->x, new_node.y - best_parent->y);
        }

        // 如果新节点有效，添加到节点列表
        if (is_within_bounds(new_node.x, new_node.y, xa, xb, ya, yb))
        {
            tree[node_count++] = new_node;

            // 重新布线：更新邻域内节点的父节点和代价
            if (node_count > 1)
            rewire(tree, node_count - 1, &new_node, poly, shape_count, seg_counts, exp);

            // 检查是否到达目标
            if (hypot(new_node.x - goal.x, new_node.y - goal.y) < step) 
            {
                int flag = 0;
                // 回溯检查是否与根节点相通
                Node current = new_node;
                for (size_t j = 0; j < MAX_NODES; j++)
                {
                    if ((current.x == tree[0].x) && (current.y == tree[0].y))
                    {
                        flag++;
                        break;
                    }
                    current = *current.parent;
                }

                if (flag > 0)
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
    }
    printf("can't find path!\n");
    return 0;
}