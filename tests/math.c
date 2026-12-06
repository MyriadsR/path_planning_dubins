#include "check.h"
#include <math_help.h>
#include <float.h>

int main(void)
{
    CLOSE(pi2pi(-M_PI),M_PI,0);
    CLOSE(pi2pi(3*M_PI),M_PI,1e-14);
    CHECK(pi2pi(DBL_MAX) > -M_PI && pi2pi(DBL_MAX) <= M_PI);
    CHECK(mod2pi(-1e-17) >= 0 && mod2pi(-1e-17) < 2*M_PI);
    CHECK(isnan(pi2pi(INFINITY)) && isnan(mod2pi(-INFINITY)) && isnan(mod2pi(NAN)) && isnan(pi2pi(NAN)));
    double line[2][2] = {{1,2},{1,2}}, normal[2];
    compute_perpendicular_vector(line,normal);
    CHECK(normal[0] == 0 && normal[1] == 0);
    line[1][0] += 1;
    compute_perpendicular_vector(line,normal);
    CHECK(normal[0] == 0 && normal[1] == -1);
    double a[] = {1,2,3,4,0}, b[] = {1,2,3,4};
    MatrixMulti(a,b,2,2,2,a+1);
    CHECK(a[1] == 7 && a[2] == 10 && a[3] == 15 && a[4] == 22);
    MatrixMulti(b,b,2,2,2,b);
    CHECK(b[0] == 7 && b[3] == 22);
    double points[][3] = {{0,0,0},{3,4,0},{3,5,0}};
    CLOSE(cal_length(points,2),6,0);
    CHECK(cal_length(NULL,-1) == 0 && sum(NULL,-2) == 0);
    int index;
    CHECK(find(a,5,7+1e-14,&index) == a+1 && index == 1);
    CHECK(!find(a,5,77,&index) && index == -1 && !find(a,5,7,NULL));
    FILE *src = tmpfile(), *dst = tmpfile();
    CHECK(src && dst);
    for (int i = 0; i < 3500; ++i) CHECK(fprintf(src,"%d %d\n",i,-i) > 0);
    rewind(src);
    CHECK(reverse(src,dst));
    rewind(dst);
    for (int i = 3499; i >= 0; --i) {
        double x,y;
        CHECK(fscanf(dst,"%lf %lf",&x,&y) == 2 && x == i && y == -i);
    }
    CHECK(!fclose(src) && !fclose(dst));
    CHECK(!reverse(NULL,NULL));
    return 0;
}
