#ifndef COLLABORATION_ROUTE_INTERNAL_H
#define COLLABORATION_ROUTE_INTERNAL_H
#include <collaboration.h>
int synchronize_with_set(const Route *route, double target, const ObstacleSet *set,
    double left, double right, double step, const char *filename);

double plan_tolerance_set(const DubinsPlan *plan, int dir, const ObstacleSet *set, double left, double right, double limit, double increment);
#endif
