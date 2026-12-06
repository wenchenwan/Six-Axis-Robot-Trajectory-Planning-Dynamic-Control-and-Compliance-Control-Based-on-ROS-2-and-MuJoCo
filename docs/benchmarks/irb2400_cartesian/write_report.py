"""Render the Chinese experiment report from preserved measurements."""
import json
from pathlib import Path

BASE = Path(__file__).resolve().parent
LABELS = {"trefoil": "空间三叶结", "conical": "变径爬升螺旋", "lissajous": "三维李萨如"}
METHODS = {"project": "仓库三阶 TOPP", "toppra": "官方 TOPPRA"}


def main():
    manifest = json.loads((BASE/"manifest.json").read_text(encoding="utf-8"))
    report = json.loads((BASE/"analysis/metrics.json").read_text(encoding="utf-8"))
    metrics = {(r["curve"], r["solver"]): r for r in report["cases"]}
    timings = {(r["curve"], r["solver"], r["stage"]): r for r in report["computation_times"]}
    curves = list(LABELS)
    text = [
        "# ABB IRB2400 复杂笛卡尔路径对照实验", "",
        "本实验在 ABB IRB2400-12/1.55 的运动学模型上，复用此前种子 42 的空间三叶结、变径爬升螺旋和三维李萨如曲线，比较仓库原三阶 TOPP 与官方 C++ TOPPRA。三条曲线位置、形状和尺寸保持不变，重新计算 IRB2400 的连续逆运动学，不复用旧 IRB1600 的关节轨迹。", "",
        "120 次正式求解均成功，仓库方法没有次优警告。本组路径中，仓库方法用约 2.6% 至 3.2% 的运动时间增量换取关节 jerk 受限、加速度连续的输出；它的求解函数耗时约 30 至 38 ms，TOPPRA 核心约 4 至 5 ms。两侧从头生成几何、计算 IK 到原生程序输出轨迹的真实端到端中位耗时约 1.6 至 1.7 s，主要耗时在共同的 Python 连续 IK。", "",
        "这是离线运动学仿真，不包含力矩、碰撞或硬件跟踪误差。上游模型没有惯性，A/J 及 TCP 限值是明示的实验设置，不是 IRB2400 的厂家额定参数。", "",
        "## 实验对象与统一输入", "",
        "| 项目 | 设置 |", "| --- | --- |",
        "| 机器人 | ROS-Industrial ABB IRB2400-12/1.55，六个独立转轴 |",
        "| TCP | tool0，无附加工具 |",
        "| 姿态 | 固定为该模型在 q=[0,0.10,-0.15,0.12,0.85,-0.05] 的 FK 姿态；旋转 V/A/J 目标均为零 |",
        "| 曲线 | 原 arm-trajectory-toolbox 点流实验的三条 seed42 解析曲线，不平移、不缩放 |",
        "| 几何表示 | 601 个连续 IK 节点，原项目 C3JointSpline 七次 Hermite；双方共享相同 q(u) 与 Cartesian p(u) |",
        "| 输出 | 约 1 ms 间隔；仓库终点取整到 1 ms，TOPPRA 保留精确终点时间 |",
        "| 正式测时 | 各配置预热 3 次，20 次测量，单逻辑 CPU 2 串行运行 |",
        "| 环境 | i5-14600KF，WSL2 Ubuntu 20.04，GCC 9.4，Eigen 3.4，C++ Release；未锁频 |",
        "| 官方版本 | TOPPRA 0.6.11，提交 8a2a9252e42089f1082d8d5d69b9852f32d0b338，Seidel |",
        "",
        "曲线的原解析参数替代旧的弧长查表时钟，只改变路径参数，不改变曲线几何。模型来源、许可及保留的关节变换见 [模型说明](model/README.md)；原曲线参数、坐标框架和复现误差见 [curves_reference.json](curves_reference.json)。", "",
        "![三条原始空间曲线](analysis/paths_3d.png)", "",
        "全部图表另提供 [12 页 PDF 图集](analysis/IRB2400_figures.pdf)。", "",
        "| 曲线 | 路径长度 m | IK 节点数 | 节点及中点 FK 最大位置误差 m |", "| --- | ---: | ---: | ---: |"]
    for case in manifest["cases"]:
        text.append("| {} | {:.6f} | {} | {:.2e} |".format(
            LABELS[case["id"]], case["path_length_m"], case["nodes"], case["max_fk_position_error_m"]))
    text += [
        "", "共同关节限值按轴 1 至 6 排列：", "",
        "| 量 | 限值 | 来源 |", "| --- | --- | --- |",
        "| 速度 rad/s | 0.9163, 0.9163, 0.9163, 2.19912, 2.19912, 2.7489 | IRB2400 URDF 速度的 35% |",
        "| 加速度 rad/s² | 0.9, 0.9, 1.1, 1.8, 1.8, 2.2 | 沿用此前 ABB 工程仿真 profile |",
        "| jerk rad/s³ | 5, 5, 7, 10, 10, 13 | 同上；仅仓库三阶方法施加 |",
        "| TCP 平移速度 m/s | 0.25 | 本次共同任务约束 |",
        "| TCP 平移加速度 m/s² | 0.8 | 本次共同任务约束 |",
        "| TCP jerk 参考 m/s³ | 5 | 仅观察与参考利用率，双方均不施加该约束 |", "",
        "两侧内部 V/A 上限均乘 0.996 数值余量。官方同时施加关节 V/A、TCP V/A：TCP V 为标量精确上界，TCP A 使用与原 RA 阶段相同的内接 16 边形保守近似；仓库最终 NLP 的 TCP A 为精确范数。原方法的自适应时间节点数分别为 190、181、173，官方固定 1001 节点。双方的约束、网格和起终点加速度条件并不完全相同，耗时差不能解释为同一数学问题的算法速度排名。", "",
        "## 轨迹运动时间与求解耗时", "",
        "| 曲线 | 仓库运动时间 s | TOPPRA 运动时间 s | 仓库增加 | 仓库 solve 中位 ms | TOPPRA 核心中位 ms |",
        "| --- | ---: | ---: | ---: | ---: | ---: |"]
    for curve in curves:
        a, b = metrics[curve, "project"], metrics[curve, "toppra"]
        text.append("| {} | {:.6f} | {:.6f} | {:.2f}% | {:.3f} | {:.3f} |".format(
            LABELS[curve], a["duration_sec"], b["duration_sec"],
            100*(a["duration_sec"]/b["duration_sec"]-1),
            timings[curve, "project", "core_ms"]["median_ms"],
            timings[curve, "toppra", "core_ms"]["median_ms"]))
    text += ["", "仓库 core_ms 是未修改 TOPPJerkSolver::solve 的完整耗时，包含其内部网格、IPM、验证与 1 kHz 输出。TOPPRA core_ms 是 computePathParametrization；其参数化重建和 PVA 输出另列 sampling_ms。下表 total_ms 包含各自 setup、核心和外部输出统计，不包含共同的 IK、CSV 输入解析和文件落盘。", "",
             "| 曲线 | 方法 | core 中位 / P95 / 最大 ms | total 中位 / P95 / 最大 ms |", "| --- | --- | ---: | ---: |"]
    for curve in curves:
        for solver in METHODS:
            def triple(stage):
                r = timings[curve, solver, stage]
                return "{:.3f} / {:.3f} / {:.3f}".format(r["median_ms"], r["p95_ms"], r["max_ms"])
            text.append("| {} | {} | {} | {} |".format(LABELS[curve], METHODS[solver], triple("core_ms"), triple("total_ms")))
    text += ["", "## 关节速度加速度和 jerk", "",
             "峰值利用率为全部采样与全部轴的最大 abs(value)/limit。平均利用率先在每一时刻取六轴最大值，再按时间积分；它不是六轴平均，也不是各轴平均后的最大值。每轴物理峰值、平均值、利用率和接近上限时间占比见 [joint_metrics.csv](analysis/joint_metrics.csv)。", "",
             "| 曲线 | 方法 | V 峰值 / 时间均值 % | A 峰值 / 时间均值 % | 区间内 J 峰值 / 时间均值 % |", "| --- | --- | ---: | ---: | ---: |"]
    for curve in curves:
        for solver in METHODS:
            r = metrics[curve, solver]
            vals = []
            for key in ("velocity", "acceleration", "jerk"):
                v = r["joint"][key]["bottleneck"]
                vals.append("{:.2f} / {:.2f}".format(100*v["peak_utilization"], 100*v["time_mean_utilization"]))
            text.append("| {} | {} | {} |".format(LABELS[curve], METHODS[solver], " | ".join(vals)))
    text += ["", "TOPPRA 表中的区间内 jerk 只包含常路径加速度区间内的 regular part，不能覆盖节点上的加速度跳变。它不代表 TOPPRA 满足有限 jerk 约束。下表另用相邻实际采样间隔求加速度差分，并在起终点连接静止加速度；这些有限值也不能为瞬时脉冲提供连续上界。", "",
             "| 曲线 | 方法 | 加速度非零跳变节点数 | 采样差分 J 最大利用率 % | 差分 J 全轴最大物理值 rad/s³ |", "| --- | --- | ---: | ---: | ---: |"]
    for curve in curves:
        for solver in METHODS:
            r = metrics[curve, solver]
            fd = r["finite_difference_jerk"]["joint"]
            text.append("| {} | {} | {} | {:.2f} | {:.3f} |".format(
                LABELS[curve], METHODS[solver],
                r["acceleration_jump_audit"]["nonzero_joint_acceleration_jump_count"],
                100*fd["bottleneck"]["peak_utilization"], max(fd["peak_abs"])))
    text += ["", "仓库三阶输出没有加速度跳变，关节 J 的采样峰值保持在限值内；TOPPRA 在内部切换和静止连接处存在加速度跳变，连续 jerk 不存在有限上界。TOPPRA 本来没有施加 J 约束，因此这些数据作为输出性质记录，不作为其二阶求解失败。 TOPPRA 三条曲线分别有 989、975、971 个内部非零加速度跳变节点，另各有两个静止连接端点；差分尖峰不是仅由端点处理造成。", "",
             "![关节约束利用率](analysis/joint_utilization.png)", "",
             "六轴完整 V/A/J 图按方法分别绘制，含正负限值和 jerk 差分曲线。TOPPRA 的 J 列采用 symlog 轴，同时显示区间内变化与跳变尖峰；仓库 J 列保留线性轴，比较数值时应注意尺度差异。TCP J 图也使用 symlog，以免大幅差分尖峰掩盖约 5 m/s³ 的常规变化。", "",
             "| 曲线 | 仓库三阶 | TOPPRA |", "| --- | --- | --- |"]
    for curve in curves:
        text.append("| {} | [六轴图](analysis/{}_project_joint_vaj.png) | [六轴图](analysis/{}_toppra_joint_vaj.png) |".format(LABELS[curve], curve, curve))
    text += ["", "## 笛卡尔速度加速度和 jerk", "",
             "平移使用三维向量范数，单位依次为 m/s、m/s²、m/s³。固定姿态使旋转 V/A/J 目标为零。对全部输出点用原生 Pinocchio 重新计算 FK、TCP 速度和 classical acceleration，核对几何链式结果；最大误差分别约为 6.1e-15 m、2.93e-13 m/s、6.53e-11 m/s²。", "",
             "| 曲线 | 方法 | V 峰值 | A 峰值 | 区间内 J 峰值 | TCP V 平均利用率 % | TCP A 平均利用率 % |",
             "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    for curve in curves:
        for solver in METHODS:
            r = metrics[curve, solver]["tcp_translation"]
            text.append("| {} | {} | {:.6f} | {:.6f} | {:.6f} | {:.2f} | {:.2f} |".format(
                LABELS[curve], METHODS[solver], r["velocity"]["peak_abs"][0],
                r["acceleration"]["peak_abs"][0], r["jerk"]["peak_abs"][0],
                100*r["velocity"]["bottleneck"]["time_mean_utilization"],
                100*r["acceleration"]["bottleneck"]["time_mean_utilization"]))
    text += ["", "仓库三条曲线的 TCP V 峰值约为共同上限的 99.6% 至 99.7%。关节速度峰值仅约为关节上限的 40% 至 47%，但 TCP 速度、关节加速度和 jerk 已更接近上限；不能用关节速度未满就判断整体约束利用不足。", "",
             "TCP jerk 的 5 m/s³ 只是诊断参考。仓库变径螺旋与李萨如的峰值为 5.619 和 5.951 m/s³，超过该参考；关节 jerk 受限不意味着 TCP jerk 也受该值约束。TOPPRA 区间内 TCP jerk 同样不覆盖加速度跳变。", "",
             "| 曲线 | TCP V/A/J 范数对照图 |", "| --- | --- |"]
    for curve in curves:
        text.append("| {} | [查看图表](analysis/{}_tcp_vaj.png) |".format(LABELS[curve], curve))
    text += ["", "逐 XYZ 的 p/pu/puu/puuu、关节 PVAJ 和 scalar v/a/j 保存在压缩轨迹 CSV 中；各方法的 tcp_timeseries.csv.gz 还直接提供 XYZ 速度、加速度、区间内 jerk、三维范数与利用率，可解压后在表格软件查看。完整峰值、均值、>=95% 占比、超限占比和差分 jerk 见 [metrics.json](analysis/metrics.json)。", "",
             "## 分阶段与真实端到端耗时", "",
             "共同几何生成、连续 IK、路径导数与样条 FK 核验单独重复 5 次。真实端到端另对每个方法和曲线重复 3 次，从新建模型和几何、IK 开始，到 C++ 子进程写出轨迹结束；包含 Python/CSV 桥接与进程启动，不包含科学绘图、诊断探针导出和报告分析。它是直接墙钟测量，与独立阶段相加的 assembled_pipeline_ms 区分。 原生程序保留各自输出格式：仓库正式运行写原生 PVA，TOPPRA 写公共 PVAJ 与几何列，因此这里不是相同文件字节量的 I/O 基准。", "",
             "| 曲线 | 方法 | 实际端到端中位 / P95 / 最大 ms |", "| --- | --- | ---: |"]
    for curve in curves:
        for solver in METHODS:
            r = timings[curve, solver, "actual_pipeline_ms"]
            text.append("| {} | {} | {:.3f} / {:.3f} / {:.3f} |".format(
                LABELS[curve], METHODS[solver], r["median_ms"], r["p95_ms"], r["max_ms"]))
    text += ["", "每组只有 3 次端到端观测，P95 是样本分位数，不是实时最坏耗时保证。求解器每组 20 次的 P95 也只描述本次本机运行。端到端差别远小于共同 IK 开销和部分运行波动，不能把核心求解倍率直接套到整个流程。", "",
             "基于缓存轨迹数组的指标计算另预热一次、重复 20 次，中位耗时约 6.77 至 13.17 ms；CSV 读取和原生 FK 审计单列。首次整批科学绘图约 20.39 s，首次全部分析约 35.53 s，这些耗时不计入求解器。阶段明细见 [computation_times.csv](analysis/computation_times.csv) 和 [actual_pipeline_timings.csv](actual_pipeline_timings.csv)。", "",
             "![求解和端到端耗时](analysis/computation_times.png)", "",
             "## 复现与数据结构", "",
             "固定模型源和 Apache-2.0 许可证保存在 model。运行环境需 Python NumPy/SciPy/Pinocchio，以及 GCC、CMake、Eigen、Pinocchio/Coal 头配置和指定提交的官方 TOPPRA checkout；分析与打包另需 Matplotlib、pypdf。本机运动学计算使用相邻 arm-trajectory-toolbox/.venv/bin/python 的 Pinocchio 3.6.0；裸 python3 存在同名包冲突，复现时应选择正确虚拟环境或配置对应 PYTHONPATH。下方 python 指已确认具备 buildModelFromUrdf API 的环境。以下从本目录执行，替换外部 checkout 路径：", "",
             "~~~bash",
             "python prepare_inputs.py --nodes 601 --repetitions 5",
             "bash build_benchmark.sh /path/to/toppra /tmp/irb2400-build",
             "for TASK_CURVE in trefoil conical lissajous; do",
             "  bash run_benchmark.sh /tmp/irb2400-build inputs/$TASK_CURVE results/$TASK_CURVE 20 3 1001",
             "done",
             "taskset -c 2 python measure_pipeline.py --build /tmp/irb2400-build --repetitions 3",
             "python analyze_results.py manifest.json",
             "python package_results.py",
             "python analyze_results.py manifest.json --refresh-timings --no-plots",
             "python write_report.py",
             "~~~", "",
             "正式计时链接未修改的仓库源文件。另一个观测版本只在最终采样前复制内部 CubicTiming，用来导出 scalar timing 和 jerk，不参与正式计时；三条曲线与未修改版本的 time/u/q/dq/ddq 逐 double 相等，最大差值为零，检查结果在 results 各目录的 project_capture_validation.json。", "",
             "| 文件或目录 | 内容 |", "| --- | --- |",
             "| manifest.json / limits.json | 机型、曲线、姿态、规划上限、公共路径准备耗时与质量 |",
             "| inputs | 双方共享的 u、q 及一至三阶导数、Cartesian 七次 Hermite 数据 |",
             "| results | 120 条正式测时和预热记录、1 ms 轨迹、节点双侧加速度与验证文件 |",
             "| analysis | 图表 PNG/PDF、逐轴指标、汇总 JSON/CSV |",
             "| actual_pipeline_timings.csv | 18 次真实完整流程墙钟记录 |",
             "| prepare_inputs.py | 原曲线高阶导数、连续 IK 和公共 C3 路径构造 |",
             "| cpp_benchmark.cpp | 双求解器适配、计时、观测验证和输出 |",
             "| analyze_results.py / write_report.py | 统一指标、原生运动学审计、科学绘图和此报告生成 |", "",
             "较大 CSV 以 gzip 无损保存，分析脚本可直接读取；重跑基准会生成普通 CSV。不要同时编译或并行运行双方计时。完整 ROS、动力学、碰撞、非固定姿态、其他 IRB2400 子型号与硬件实验均不在本次结论范围内。", ""]
    (BASE/"README.md").write_text("\n".join(text), encoding="utf-8")


if __name__ == "__main__":
    main()
