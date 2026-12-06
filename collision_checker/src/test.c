#include <chk_collision.h>
#include <stdio.h>
#include <time.h>

int main()
{
    // double a[2][2] = {{3.0, 1.0}, {4.0, 6.0}};
    // double b[6][2] = {{1.0, 6.0},
    //                 {2.0, 1.0},
    //                 {5.0, 7.0},
    //                 {4.0, 9.0},
    //                 {2.0, 9.0},
    //                 {1.0, 6.0}};

    // int seg = sizeof(b) / sizeof(b[0]) - 1;
    // printf("%d\n", chk_line_collision(a, b, seg));

    printf("chk_line_exp_collision test.\n");
    double line[2][2] = {{5.0, 6.0}, {7.0, 7.0}};
    double poly[2][MAX_VERTICES][2] = {
        {{0.0, 0.0}, {5.0, 0.0}, {5.0, 5.0}, {0.0, 5.0}, {0.0, 0.0}},
        {{6.0, 6.0}, {8.0, 6.0}, {8.0, 8.0}, {6.0, 8.0}, {6.0, 6.0}}
    };
    int seg_counts1[2] = {4, 4};         // 注意不能用sizeof(poly[0]) / sizeof(poly[0][0])，因为固定最大顶点数是10
    double exp1 = 0.0;
    printf("final:%d\n", chk_line_exp_collision(line, poly, 2, seg_counts1, exp1));

    printf("chk_arc_poly_collision test.\n");
    double a[2][MAX_VERTICES][2] = {
        {{0.0, 0.0}, {5.0, 0.0}, {10.0, 8.0}, {5.0, 5.0}, {0.0, 5.0}, {0.0, 0.0}},
        {{15.0, 0.0}, {20.0, 0.0}, {20.0, 4.0}, {15.0, 4.0}, {15.0, 0.0}}
    };
    int seg_counts2[2] = {5, 4};
    double exp_l = 2;
    double exp_r = 2;
    Arc arc = {0};
    arc.x = 13;
    arc.y = 2;
    arc.radius = 2;
    arc.init_angle = M_PI / 4;
    arc.end_angle = M_PI / 2 * 3;
    printf("final:%d\n", chk_arc_poly_collision(arc, a, 2, seg_counts2, exp_l, exp_r));

    srand(time(NULL));
    double obs[5][MAX_VERTICES][2];
    memset(obs, 0, sizeof(obs));
    int rang_length[2] = {0, 100};
    int rang_width[2] = {0, 100};
    int length[2] = {5, 10};
    int width[2] = {5, 10};
    double start[2] = {5, 10};
    double goal[2] = {95, 90};
    if (rand_gen_rec_obs(obs, 5, 10, rang_length, rang_width, length, width, start, goal) != 5) return 1;

    FILE *file;
    file = fopen("./obs.txt", "w");
    if (!file) return 1;
    for (size_t i = 0; i < 5; i++)
    {
        for (size_t j = 0; j < 5; j++)
        {
            fprintf(file, "%f %f\n", obs[i][j][0], obs[i][j][1]);
        }
    }
    fclose(file);

    return 0;
}