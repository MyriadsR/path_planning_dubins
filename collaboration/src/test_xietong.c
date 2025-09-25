#include <collaboration.h>

int main()
{
    // 读取角度数据
    double degree[144];
    int count = 0;
    FILE *file;
    file = fopen("../bin/degree.csv", "r");
    // 读取文件内容到数组
    while (fscanf(file, "%lf", &degree[count]) == 1)
    {
        count++;
        if (count >= 144)
            break; // 防止数组越界
    }
    fclose(file);
    return 0;
}