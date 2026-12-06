# TOPP 与 TOPPRA 运行时间基准

此目录保存 2026 年 12 月 7 日的关节路径微基准输入与原始结果。测试范围、数值汇总、在线使用边界及约束差异见 [TOPP 实现解析第 13 节](../../TOPP_IMPLEMENTATION_ANALYSIS.zh-CN.md#13-与官方-toppra-的同机耗时比较)。

| 文件 | 内容 |
| --- | --- |
| [project_topp_bench.cpp](project_topp_bench.cpp) | 直接调用本项目原始 TOPPJerkSolver::solve，包含内部采样与审计 |
| [toppra_bench.cpp](toppra_bench.cpp) | 调用官方 C++ TOPPRA 与 ConstAccel，分别测核心和含输出时间 |
| [project_results.tsv](project_results.tsv) | 每条路径 3 次预热和 20 次正式测量，正式记录的 phase 为 measured |
| [toppra_results.csv](toppra_results.csv) | 两条路径乘三个固定网格，各 20 次正式测量 |

## 环境与版本

- CPU 为 Intel Core i5-14600KF，WSL2 Ubuntu 20.04，固定逻辑 CPU 2，双方串行测量，未锁定频率。
- GCC 9.4，Eigen 3.4。编译项目头文件时使用现有 Pinocchio 3.6 和 Coal 3.0.4 的 include 配置。
- 项目求解器源文件 SHA256 为 e5d4344d3c95bbdbc83ffafc7a89aa209aa17a7ebab2c864d279ca4c0d2fc347，与源码基线 d8b6f16 对应文件一致。
- 官方 TOPPRA 0.6.11，提交 8a2a9252e42089f1082d8d5d69b9852f32d0b338，Eigen 与 Seidel 配置，未启用 Pinocchio、GLPK 或 qpOASES。

两侧 q(u) 和有效 V/A 限值相同。项目使用自适应网格并限制 jerk 与端点加速度；官方使用固定 64、256、1000 个区间，不约束 jerk。官方含输出时间也不包含项目独有的四分点审计、jerk 优化或网格加密，不能把耗时比理解为同问题的等价算法比较。

## 编译与运行

以下命令在 Linux 或 WSL 的仓库根目录运行。先准备好上述依赖以及指定提交的官方 TOPPRA 外部 checkout。修改 TASK_TOPPRA 为其路径，TASK_OUT 使用独立输出目录；命令不会修改求解器源码。

~~~bash
TASK_REPO="$(pwd)"
TASK_TOPPRA="/path/to/toppra"
TASK_OUT="$(mktemp -d /tmp/topp-runtime.XXXXXX)"

g++ -std=c++17 -O3 -DNDEBUG -fno-math-errno -ffp-contract=fast -mtune=native \
  -I"$TASK_REPO/src/lite6_studio_planner/include" \
  -I"$TASK_REPO/src/lite6_kinematics/include" \
  -I"$TASK_REPO/src/lite6_interfaces/include" \
  $(pkg-config --cflags pinocchio coal) \
  "$TASK_REPO/docs/benchmarks/topp_runtime/project_topp_bench.cpp" \
  "$TASK_REPO/src/lite6_studio_planner/src/topp_jerk_solver.cpp" \
  -o "$TASK_OUT/project_bench"

cmake -S "$TASK_TOPPRA/cpp" -B "$TASK_OUT/toppra-build" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DPYTHON_BINDINGS=OFF \
  -DBUILD_SHARED_LIBS=OFF -DBUILD_WITH_PINOCCHIO=OFF \
  -DBUILD_WITH_qpOASES=OFF -DBUILD_WITH_GLPK=OFF
cmake --build "$TASK_OUT/toppra-build" -j2

g++ -std=c++17 -O3 -DNDEBUG $(pkg-config --cflags eigen3) \
  -I"$TASK_TOPPRA/cpp/src" -I"$TASK_OUT/toppra-build/src" \
  "$TASK_REPO/docs/benchmarks/topp_runtime/toppra_bench.cpp" \
  "$TASK_OUT/toppra-build/src/libtoppra.a" -pthread \
  -o "$TASK_OUT/toppra_bench"

taskset -c 2 "$TASK_OUT/project_bench" 20 3 > "$TASK_OUT/project_results.tsv"
taskset -c 2 "$TASK_OUT/toppra_bench" 20 3 > "$TASK_OUT/toppra_results.csv"
~~~

不要并行运行双方计时或在后台编译期间测量。命令参数 20 和 3 分别是正式测量次数与预热次数；原始数据的单位 ms 是计算墙钟时间，duration_sec 或 duration 是生成轨迹的运动时长。

## 数据解释

项目侧 ok 为原 solve 返回值，warnings 记录数值次优提示。官方侧 ok 表示求解返回成功且参数化、输出有限值检查通过；速度、加速度和差分 jerk 的比例保留为独立观测，不把未约束的 jerk 当作失败。

官方 max_v_ratio 与 max_a_ratio 的分母是已经乘 0.996 的有效内限，max_discrete_jerk_ratio 的分母为 200 rad/s³。TOPPRA 输出在最后一个采样点使用精确终点时间；项目按自身实现取整到 1 ms 并输出静止终点，因此两侧输出与审计过程并不完全相同。

该目录是可复现的计时材料，不是全工作空间性能认证或硬实时验收测试。
