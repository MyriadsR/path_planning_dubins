# path_planning_dubins

基于 **C11** 与 **CMake** 实现的多无人机 2D 避障与时间协同 Dubins 路径规划框架，无外部第三方依赖。系统完整覆盖前端采样搜索、2D 凸安全飞行走廊构建（借鉴 [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) 的 FIRI / SFC 思想）、走廊约束航点优化、Dubins 曲线平滑、7 类曲率有界路径增程、水注法（Water-Filling）多机时间同步及连续机间防碰撞验证。

---

## 核心算法流水线

```text
障碍物集合 (ObstacleSet 预计算 AABB + 边缓存)
   │
   ▼
1. 前端路径骨架 (sample_planning)
   ├─ 起终点直连快通路
   ├─ Anytime Informed RRT*-Geo（转角约束 + 椭球采样持续优化 + 末端直连）
   └─ rrt_prune_path（精确最短子序列 DP 修剪 + 弦向二分拉直 + 再修剪）
   │
   ▼
2. 2D FIRI 凸安全飞行走廊 (collision_checker / safe_corridor)
   ├─ 沿每段骨架在白化椭圆空间迭代生成分离超平面 + 欧氏最近点兜底（保证种子在内、零侵入障碍）
   ├─ 矩形整体分离 + 非凸多边形/开放折线逐边凸分离，Sutherland-Hodgman 裁剪输出 H/V 表示与 Chebyshev 内接圆
   └─ sfc_optimize_waypoints：在相邻走廊重叠凸区 Q_k = P_{k-1} ∩ P_k 内拉直航点、推离障碍壁并消去冗余点
   │
   ▼
3. 走廊感知 Dubins 平滑 (dubins_curve / prepare_route_corridor)
   └─ 中间航点 7 候选切向 × 3 候选转弯半径分层 DP，结合解析圆弧走廊裕度 curve_margin 与连续 (left, right) 避障校验
   │
   ▼
4. 多机时间协同增程与机间防碰 (collaboration)
   ├─ 解析净距判断 O3 左右增程方向 + 双侧增程余量评估（支持 CCC、O1~O6 七类 Dubins 增程）
   ├─ Water-Filling 均摊各航段增程量，将全部无人机精确同步至同一航程
   └─ check_trajectory_pair 分块 AABB 快进 + 连续单位速度轨迹最小间距校验，冲突时定向重规划冲突机并原子发布输出
```

---

## 模块结构

依赖关系：`math_help` → `collision_checker` → (`dubins_curve`, `sample_planning`) → `collaboration`

```text
path_planning_dubins/
├── CMakeLists.txt             # 根 CMake 构建配置与 CTest 入口
├── cmake/Project.cmake        # 统一 C11、编译选项与子模块依赖辅助宏
├── math_help/                 # 角度规约 (mod2pi/pi2pi)、矩阵/向量运算、文件读写与路径长度计算
├── collision_checker/         # 碰撞检测、ObstacleSet 缓存、2D FIRI 安全走廊与随机障碍生成
│   ├── include/chk_collision.h
│   ├── include/safe_corridor.h
│   └── src/
│       ├── obstacle_set.c          # 多边形 AABB、闭合/矩形标记及边向量预计算缓存
│       ├── chk_line_exp_collision.c # 局部 (s,t) Liang-Barsky OBB、圆角胶囊体、单次 O(V) 解析净距
│       ├── chk_arc_poly_collision.c # 紧致圆弧扇区 AABB、平方径向距离与内外圆共享边投影
│       ├── chk_dubins_collision.c   # Dubins 多段直线/圆弧组合避障检测
│       ├── chk_cross_collision.c    # 同时间网格采样交叉检测
│       ├── safe_corridor.c          # 2D FIRI 凸走廊膨胀、重叠求交与走廊内航点优化
│       └── gen_obs.c                # 矩形障碍生成与多起终点避让
├── dubins_curve/              # 6 类 Dubins 求解、CCC/O1~O6 增程、route.c 内存平滑与走廊感知平滑
├── sample_planning/           # RRT / RRT* / Informed RRT*-Geo 建树与 DP 路径修剪
├── collaboration/             # 多机协同增程 (elongation_strategy.c)、同步与避碰 (routes.c)、主入口 (main.c)
│   ├── record/                # 经典障碍物地图 obs.txt 及参考记录
│   └── bin/                   # MATLAB 绘图脚本与参考数据
└── tests/                     # 6 个测试程序、共 42 项 CTest 单元测试与集成测试
```

---

## 快速构建与测试

### 环境要求

- C11 编译器：GCC（推荐 11+ / Windows MinGW-w64 GCC 14.2）或 Clang
- CMake 3.16+ 与 Make / Ninja

### 根项目全量构建与 CTest

**Windows（PowerShell + MinGW Makefiles）：**

```powershell
cmake -S . -B build/release -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build/release -j 4
ctest --test-dir build/release -j 4 --output-on-failure
```

**Linux / macOS：**

```bash
cmake -S . -B build/release -DCMAKE_BUILD_TYPE=Release
cmake --build build/release -j
ctest --test-dir build/release --output-on-failure
```

> 所有五个子模块（`math_help`、`collision_checker`、`dubins_curve`、`sample_planning`、`collaboration`）均支持在子目录单独执行 `cmake -S <module> -B build/<module>` 独立构建，全量通过 `-std=c11 -O3 -Wall -Wextra -Werror`。

---

## 运行多机协同规划示例

主程序 `main` 接受两个可选命令行参数：障碍物矩形文件路径与随机种子（支持任意数量的矩形障碍物，每 5 行为一个闭合矩形顶点 `x y`）：

```powershell
# 使用默认 6 障碍经典地图与固定种子 12345 运行
.\build\release\collaboration\main.exe collaboration\record\obs.txt 12345
```

运行成功后将在当前工作目录**原子发布** 12 个空格分隔的文本文件（可直接供 `collaboration/bin/` 下的 MATLAB 脚本绘图）：

| 文件名 | 列格式 | 说明 |
|---|---|---|
| `output{0..2}.txt` | `x y` | 每架无人机的逆序航点骨架（`goal → start`） |
| `output_reverse{0..2}.txt` | `x y` | 正序航点骨架（`start → goal`） |
| `output_rrt_dubins{0..2}.txt` | `x y yaw` | 走廊感知 Dubins 平滑后的初始轨迹 |
| `rrt_elongation{0..2}.txt` | `x y yaw` | 时间协同增程并验证无碰撞/无冲突后的最终轨迹 |

---

## 性能与质量实测

基于 Windows + MinGW GCC 14.2.0 (`-std=c11 -O3 -Wall -Wextra -Werror`) 实测结果：

### 1. 碰撞检测微基准（吞吐量：万次/秒）

| 障碍物数 | 查询类型 | 朴素基线 | 局部几何重构 | 重构 + `ObstacleSet` 缓存 |
|---:|---|---:|---:|---:|
| 6 | 扩展直线 OBB (`chk_LR_line_exp_collision`) | 117.13 | 684.96 (**5.85×**) | 2,123.98 (**18.13×**) |
| 6 | 增程方向解析净距 (`judge_elong_dir`) | 7.77 | 550.41 (**70.88×**) | 1,609.02 (**207.21×**) |
| 6 | 圆弧环形扇区 (`chk_arc_poly_collision`) | 67.23 | 472.03 (**7.02×**) | 578.46 (**8.60×**) |
| 50 | 扩展直线 OBB (`chk_LR_line_exp_collision`) | 23.58 | 133.36 (**5.66×**) | 1,201.62 (**50.96×**) |
| 50 | 增程方向解析净距 (`judge_elong_dir`) | 0.39 | 91.23 (**233.92×**) | 442.75 (**1,135.25×**) |
| 50 | 圆弧环形扇区 (`chk_arc_poly_collision`) | 15.63 | 217.96 (**13.94×**) | 278.02 (**17.78×**) |

### 2. 2D FIRI 走廊规划前后对比（连续 20 个随机种子 `2026–2045`）

| 指标 | 6 障碍旧版 | 6 障碍新版 (SFC) | 12 障碍窄通道旧版 | 12 障碍窄通道新版 (SFC) |
|---|---:|---:|---:|---:|
| 任务成功率 | 19 / 20 (95%) | **20 / 20 (100%)** | 20 / 20 (100%) | **20 / 20 (100%)** |
| 中位端到端耗时 | 269 ms | **139 ms** | 153 ms | **85 ms** |
| 平均 RRT* 调用次数 | 12.05 次 | **5.75 次 (-52.3%)** | 3.65 次 | **3.25 次** |
| 平均协同后总航程（三机合计） | 390.12 m | **340.39 m (-12.7%)** | 481.06 m | **338.02 m (-29.7%)** |
| 平均 Dubins 航段数（三机合计） | 9.95 段 | **6.80 段 (-31.7%)** | 9.05 段 | **4.95 段 (-45.3%)** |
| 全局最小机间距离 | 5.122 m | **5.389 m** | 5.265 m | **24.047 m** |

---

## 自动化测试套件（42 项 CTest）

| 测试目标 | 覆盖内容 |
|---|---|
| `check_math` | 角度规约、矩阵乘法、文件反转与 `NaN`/`Inf` 边界 |
| `check_geometry` | 线段/OBB/胶囊体/圆弧边界测试 + **2,400 随机场景（4,800 多边形）独立 `long double` 差分验证**（净距误差 `< 1e-14`） |
| `check_corridor` | **600 随机场景 2D FIRI 零侵入/非凸/种子包含不变式**、重叠区优化、7 m 强制窄缝 20/20 一次通过、RRT* 等价性与 12 文件格式验证 |
| `check_curves` | 6 类 Dubins 最短路径、网格一致性及 CCC/O1~O6 全 7 类增程验证 |
| `check_tree` | RRT / RRT* / RRT*-Geo 树结构不变式、转角约束与路径修剪校验 |
| `check_group` | Water-Filling 分配、**1,200 对轨迹分块快进精确差分**、3 机端到端避障与协同验证、6 机编队论文算例及原子发布回滚测试 |
