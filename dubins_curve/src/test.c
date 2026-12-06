#include <math_help.h>
#include <dubins_curve.h>
#include <stdio.h>

int main()
{
    // 初始化
    DubinsCurve curve;
    curve.DubinsMode[0] = DUBINS_L;
    curve.DubinsMode[1] = DUBINS_S;
    curve.DubinsMode[2] = DUBINS_L;
    curve.DubinsLength[0] = DUBINS_NONE;
    curve.DubinsLength[1] = DUBINS_NONE;
    curve.DubinsLength[2] = DUBINS_NONE;
    curve.max_curv = 0.1;
    curve.start[0] = 0;
    curve.start[1] = 0;
    curve.start[2] = M_PI / 2;
    curve.goal[0] = 100;
    curve.goal[1] = 100;
    curve.goal[2] = 0;
    curve.step = 0.01;

    const char *filename1 = "output.txt";
    // double cost = PathGen(curve.start, curve.goal, curve.max_curv, curve.step, filename1);
    double cost = PathGen(curve.start, curve.goal, curve.max_curv, curve.step, filename1);

    // ccc: s(2, 3, 30°)  g(5, 6, -45°)  max_curv = 0.05
    // o1:  s(-4.5537, -1.3816, 2.6500)  g(-√3, -2, 0)  max_curv = 1
    // o2:  s(1.5350, -0.2869, 5.7537)   g(0, -1, 0)    max_curv = 1
    // o3:  s(2, 3, 30°)   g(8, 8, 0)    max_curv = 1
    // o4:  s(0, 0, -30°)   g(3.5, 0, 30°)    max_curv = 1
    // o5:  s(1.6253, -3.9714, 3.9600)   g(-√3, -2, 0)    max_curv = 1
    // o6:  s(-4.4641, 1.4021, 0.5136)   g(-√3, 0, 0)   max_curv = 1
    
    // const char *filename2 = "output_elongation.txt";
    // Dubins_Elongation(curve.start, curve.goal, curve.max_curv, curve.step, 3 * curve.max_curv, filename2);

    return cost == DBL_MAX;

}