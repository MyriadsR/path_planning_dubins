#ifndef DUBINS_ROUTE_H
#define DUBINS_ROUTE_H
#include <dubins_curve.h>

typedef struct {
    DubinsPlan *sections;
    int count;
    double length; /* world units */
} Route;

int reverse_file(const char *source, const char *destination);
int read_rectangles(const char *filename, double poly[][MAX_VERTICES][2], int count);
int prepare_route(Route *route, const char *waypoints, double initial_yaw, double final_yaw,
    double poly[][MAX_VERTICES][2], int count, int edges[], double left, double right);
int write_route(const Route *route, const DubinsSegments paths[], double step, const char *filename);
#endif
