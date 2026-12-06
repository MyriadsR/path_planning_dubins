#include <collaboration.h>

int main(int argc, char **argv)
{
    // 读取角度数据
    double degree[144];
    int count = 0;
    FILE *file;
    file = fopen(argc > 1 ? argv[1] : "degree.csv", "r");
    if (!file) return 1;
    // 读取文件内容到数组
    while (fscanf(file, "%lf", &degree[count]) == 1)
    {
        count++;
        if (count >= 144)
            break; // 防止数组越界
    }
    int failed = ferror(file) || count != 144;
    return fclose(file) != 0 || failed;
}