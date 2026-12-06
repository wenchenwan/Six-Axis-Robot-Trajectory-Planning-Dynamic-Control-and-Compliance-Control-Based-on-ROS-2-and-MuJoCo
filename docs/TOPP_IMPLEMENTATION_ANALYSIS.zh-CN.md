# TOPP 三阶时间参数化实现解析

本项目在既定几何路径上优化运动时间，使用自行实现的 C++ 三阶 jerk 受限 TOPP 求解器。整体方法是二阶 TOPP-RA 热启动、连续 FIR 平滑初值、三阶直接转录、带状原始对偶内点法，以及基于约束审计的自适应网格加密。

TOPP 的任务是确定沿路径运动的时间规律。路径构造、拐角平滑和连续逆运动学先于 TOPP 完成；碰撞、位置限位和奇异性还由编译器检查。求解器约束关节速度、加速度和 jerk，并按调用方式附加笛卡尔速度、加速度约束，不包含力矩约束。

源码基线为提交 d8b6f16a6471076c284f0ba07a8c61c705a2ec4b。下文行号对应这一版本，路径链接均相对于本文件所在目录。

## 1 核心文件与执行流程

| 文件 | 作用与阅读入口 |
| --- | --- |
| [topp_jerk_solver.hpp](../src/lite6_studio_planner/include/lite6_studio_planner/topp_jerk_solver.hpp#L16) | 输出结构、求解选项和 TOPPJerkSolver 接口 |
| [topp_jerk_solver.cpp](../src/lite6_studio_planner/src/topp_jerk_solver.cpp#L2382) | solve 总流程、TOPP-RA、约束、IPM、轨迹重建与审计 |
| [curve_geometry.hpp](../src/lite6_studio_planner/include/lite6_studio_planner/curve_geometry.hpp#L145) | JointPath、C3JointSpline 和几何导数接口 |
| [program_compiler.cpp](../src/lite6_studio_planner/src/program_compiler.cpp#L942) | 几何构造、求解器选择、TOPP 调用及最终验证 |
| [kinematic_limits.yaml](../src/lite6_kinematics/config/kinematic_limits.yaml#L1) | 关节与笛卡尔运动上限 |
| [test_geometry_topp_collocation.cpp](../src/lite6_tests/test/test_geometry_topp_collocation.cpp#L420) | 路径一致性、约束、取消与次优输出相关测试 |

~~~mermaid
flowchart TD
    A["运动指令与几何路径构造"] --> B["关节路径 q(u) 及一至三阶导数"]
    B --> C["自适应路径网格"]
    C --> D["二阶 TOPP-RA 与 FIR 初值"]
    D --> E["三阶带状内点法"]
    E --> F["刷新时间中点并再次优化"]
    F --> G["区间检查与 1 kHz 审计"]
    G -->|超限且可继续加密| H["插入节点并转移旧解"]
    H --> E
    G -->|通过| I["1 kHz 轨迹与编译器验证"]
    G -->|求解或加密额度耗尽| J["返回规划失败"]
~~~

主入口 TOPPJerkSolver::solve 在 cpp 第 2382 行，内部主要函数如下。

| 函数 | 起始行 | 作用 |
| --- | --- | --- |
| PathSampler::eval | 61 | 获取路径导数和当前位置对应的运动比例 |
| run_topp_ra_2nd | 283 | 二阶可控集反向递推与正向速度生成 |
| BandedSQD | 345 | 带状 KKT 矩阵的 LDLᵀ 分解与求解 |
| for_each_ineq | 713 | 统一生成不等式值、解析梯度和 Hessian |
| build_initial_guess | 1130 | 从 RA 结果构造平滑三阶初值 |
| solve_3rd_order_ipm | 1292 | 三阶非线性时间优化 |
| build_grid_data | 2116 | 缓存节点左右侧及中点几何信息 |
| refresh_time_midpoints | 2165 | 按当前三次时间律刷新时间中点位置 |
| evaluate_1khz | 2204 | 区间审计、毫秒采样及轨迹输出 |

## 2 哪些运动调用 TOPP

Studio 编译器不会把所有运动都送入这一求解器。

| 运动情况 | 几何路径和算法 | 编译器源码 |
| --- | --- | --- |
| MoveL 与两种 MoveC | CompositeCartesianPath，经连续 IK 转为关节样条，再调用 TOPP | 第 553、942 行 |
| 带 blend 的多点 MoveJ 或 MoveP 连续组 | JointCompositePath，再调用关节约束 TOPP | 第 1064、1306 行 |
| 单目标或折叠为单段的关节组 | MultiAxisSCurve | 第 1268 行 |
| 仅指定位置的笛卡尔 MovePVA | C3CartesianSpline，再进入同一笛卡尔 TOPP 流程 | 第 1407 行 |
| 仅指定位置的多点关节 MovePVA | C3JointSpline，再调用 TOPP；位置过冲时改用 JointPVASolver | 第 1560、1589、1618 行 |
| 单目标、仅指定位置的关节 MovePVA | S 曲线 | 第 1527 行 |
| 显式中间速度、加速度或段时间的 MovePVA | CartesianCollocationSolver 或 JointPVASolver | 第 1441、1642 行 |

连续运动组由 blend 和相同运动空间等条件决定。一次 TOPP 求解对整个运动块施加首尾静止条件；块内平滑连接的中间路点可以连续通过。

MoveP 虽然接收笛卡尔目标，但目标先经 IK 转成关节点，后续仍在关节空间构造路径。关节组调用 TOPP 时传入空的 cart_path，因此不能把 MoveP 理解为保持指定 TCP 曲线，或自动附带 TCP 速度、加速度限制。

笛卡尔调用链见 [program_compiler.cpp 第 942 行](../src/lite6_studio_planner/src/program_compiler.cpp#L942)：

~~~text
plan_cartesian_path
  -> build_cartesian_joint_path
  -> TOPPJerkSolver::solve(joint_path, &cart_path, ...)
  -> verify_sampled_trajectory_1khz
  -> populate_execution_block
~~~

## 3 TOPP 输入的几何路径

### 3.1 路径和时间分离

用归一化参数 $u\in[0,1]$ 描述六关节几何路径：

$$
q(t)=q(u(t)).
$$

$u$ 表示路径进度，不是时间，也不要求是物理弧长。JointPath::eval 提供 $q,q_u,q_{uu},q_{uuu}$。TOPP 改变 $u(t)$，输出位置仍通过原关节路径在相应 $u$ 处求值得到。

关节折线和笛卡尔线段、圆弧的拐角通过七阶 Bézier 等曲线实现 C³ 几何连接。C3JointSpline 使用分段七次 Hermite，匹配节点位置及一至三阶路径导数。几何平滑本身不决定运动时间。

### 3.2 笛卡尔路径如何转换为关节样条

[build_cartesian_joint_path](../src/lite6_studio_planner/src/program_compiler.cpp#L642) 的主要步骤是：

1. 覆盖几何段边界，按约 5 mm 的伪弧长步长放置初始 IK 节点。
2. 以前一个节点及路径导数预测关节位置，再做连续 IK 或 Newton 修正，检查分支跳变和奇异性。
3. 用 LOCAL_WORLD_ALIGNED TCP Jacobian 求路径一、二阶关节导数：

   $$
   Jq_u=V_u,\qquad
   Jq_{uu}=V_{uu}-\dot J(q,q_u)q_u.
   $$

4. 对已计算的 $q_{uu}$ 作局部中心或单边差分，估计节点三阶导数 $q_{uuu}$，再构建七次 Hermite 关节样条。
5. 在各区间的四分之一、中点和四分之三处用 FK 对照笛卡尔路径；位置误差超过 5 μm 或旋转误差超过 $5\times10^{-5}$ rad 时增加节点。

因此，三阶节点导数的构造包含差分估计。样条建好后，TOPP 获取的是样条多项式的导数。笛卡尔路径与其关节样条之间通过 FK 残差控制近似误差。

## 4 约束如何转为路径时间约束

令 $v=\dot u$、$a=\ddot u$、$j=\dddot u$，并用撇号表示相对于 $u$ 的导数。链式法则给出：

$$
\dot q=q'v,
$$

$$
\ddot q=q''v^2+q'a,
$$

$$
\dddot q=q'''v^3+3q''va+q'j.
$$

源码直接使用这些公式，见 [topp_jerk_solver.cpp 第 2236 行](../src/lite6_studio_planner/src/topp_jerk_solver.cpp#L2236)。

对关节 $k$，给定按局部运动比例缩放后的上限 $V_k,A_k,J_k$，约束为：

$$
|q'_kv|\le V_k,\qquad
|q''_kv^2+q'_ka|\le A_k,
$$

$$
|q'''_kv^3+3q''_kva+q'_kj|\le J_k.
$$

例如，即使路径速度 $v$ 恒定，路径曲率项 $q''v^2$ 仍会产生关节加速度，三阶几何项 $q'''v^3$ 仍会产生 jerk。因此弯曲处可能必须减速。

附带 cart_path 时，还约束平移与旋转的速度和加速度。平移部分是：

$$
\|p'v\|\le V_{\mathrm{trans}},\qquad
\|p''v^2+p'a\|\le A_{\mathrm{trans}}.
$$

旋转部分使用路径角速度系数 w_s 及其路径导数 w_ss，分别构造 $\omega=w_s v$ 和 $\alpha=w_{ss}v^2+w_s a$，不是直接对欧拉角作同样处理。

局部比例的读取优先级是 cart_path、JointPath::options_at、调用方默认比例。几何分段边界会检查左右侧，并对相应节点采用较严格的比例，避免在切换处漏掉限制。

## 5 自适应网格与二阶热启动

### 5.1 网格生成

solve 先扫描 1024 个均匀区间，并给每个几何段补充 12 个子区间。关节部分的密度指标包括：

$$
\rho(u)=\max_k\left\{
\frac{|q'_k|}{0.020},
\sqrt{\frac{|q''_k|}{0.016}}
\right\}.
$$

附带笛卡尔路径时还加入平移、旋转的一阶和二阶变化指标。对密度积分后放置等密度网格，密度网格的区间基数限定在 64 至 300。随后额外固定几何段边界、补充分段节点，并在首尾 jerk ramp 区域增加渐变间距节点。

因此实际初始区间数可以超过 300；300 只限制密度网格基数。实现还合并过近自由节点，避免生成数值条件差的极短区间。

### 5.2 TOPP-RA 反向与正向扫描

[run_topp_ra_2nd](../src/lite6_studio_planner/src/topp_jerk_solver.cpp#L283) 使用速度平方 $x=v^2$。对路径区间 $\Delta u_i$，二阶状态关系变为：

$$
x_{i+1}=x_i+2\Delta u_i a_i.
$$

关节加速度约束则成为关于 $(a_i,x_i)$ 的线性不等式：

$$
-A_k\le q'_ka_i+q''_kx_i\le A_k.
$$

反向扫描从终点 $x_N=0$ 出发，用上下界两两消元计算各节点可控集 $[k_{\mathrm{lo},i},k_{\mathrm{hi},i}]$。它表示从该节点出发，后续仍可满足离散二阶约束并到达终点的速度平方范围。正向扫描从 $x_0=0$ 出发，每步选取能进入下一可控集的最大允许加速度。

笛卡尔加速度范数在这一阶段使用内接 16 边形保守近似，右端缩小 $\cos(\pi/16)$。得到的区间时间按下式累加：

$$
\Delta t_i=\frac{2\Delta u_i}{\sqrt{x_i}+\sqrt{x_{i+1}}}.
$$

RA 结果用于热启动和数值尺度参考。代码部分文案称其时间为 lower-bound，但这里包含网格离散、限值余量和保守多边形约束，不应据此把它当作连续三阶原问题的已证明全局时间下界。

### 5.3 连续 FIR 平滑初值

二阶 RA 允许加速度跳变，不能直接满足 jerk 约束。build_initial_guess 对原始速度曲线作连续 boxcar FIR 平滑，利用原始速度的一次、二次累计积分精确计算平滑后的路径进度、速度和加速度，再用二分法反求各路径节点的时间。

平滑窗口根据加速度与 jerk 上限估计。若初始 jerk 比例仍明显过大，就作一次时间拉伸：

$$
(v,a,\Delta t)\longmapsto
(v/\gamma,a/\gamma^2,\gamma\Delta t).
$$

这些操作只构造初始迭代点。最终时间分配仍由后续三阶优化决定。

## 6 三阶直接转录与内点法

### 6.1 优化变量和精确区间关系

设网格有 $N$ 个区间。变量为内部节点的路径速度 $v_i$、路径加速度 $a_i$，以及所有区间时长 $h_i>0$。首尾固定：

$$
v_0=a_0=v_N=a_N=0.
$$

每段采用常标量路径 jerk：

$$
j_i=\frac{a_{i+1}-a_i}{h_i}.
$$

区间内部的时间律为：

$$
u(t_i+\tau)=u_i+v_i\tau+\frac12a_i\tau^2+\frac16j_i\tau^3.
$$

由此得到两条精确等式：

$$
v_{i+1}-v_i=\frac12(a_i+a_{i+1})h_i,
$$

$$
\Delta u_i=\frac12(v_i+v_{i+1})h_i
+\frac1{12}(a_i-a_{i+1})h_i^2.
$$

优化目标是：

$$
\min T=\sum_{i=0}^{N-1}h_i.
$$

这些等式见 [eval_eq](../src/lite6_studio_planner/src/topp_jerk_solver.cpp#L1370)。它们是分段常 jerk 三次时间律的精确积分关系。

### 6.2 不等式实现

统一的 for_each_ineq 负责枚举约束值、解析梯度和 Hessian，主要包括：

| 约束 | 检查位置或实现形式 |
| --- | --- |
| 路径速度上下界 | 内部节点及区间时间中点 |
| 区间时长下界 | 所有区间，避免趋于零造成数值问题 |
| 关节加速度 | 内部节点及时间中点，分段边界必要时兼顾两侧 |
| TCP 平移与旋转加速度 | 附带 cart_path 时，使用精确平方范数约束 |
| 关节 jerk | 每个区间的左右端点及时间中点 |
| 防止路径倒退 | 内部区间的速度 Bernstein 系数非负，首尾区间使用中点速度下界 |

这里的常数 $j_i$ 是路径参数的 jerk。关节 jerk 还包含 $q'''v^3$ 和 $3q''va$，通常不会在区间内部保持常数。

为避免 jerk 表达式除以很小的 $h_i$，实现将关节 jerk 不等式乘以正时长，等价写成：

$$
\left|q'_k(a_{i+1}-a_i)
+(3q''_kva+q'''_kv^3)h_i\right|\le J_kh_i.
$$

三阶 NLP 中，笛卡尔加速度使用真实平方范数；16 边形近似仅用于二阶 RA 热启动。

### 6.3 带状原始对偶内点法

solve_3rd_order_ipm 自行实现 Newton 型原始对偶内点法，并没有调用 IPOPT。对不等式 $g(z)\le0$，引入正松弛变量 $s$ 和正乘子 $\lambda$，处理：

$$
g(z)+s=0,\qquad s_m\lambda_m\approx\mu.
$$

消去松弛变量和不等式乘子增量后，Newton 系统的形式为：

$$
\begin{bmatrix}
H+G^\mathsf{T}S^{-1}\Lambda G+\delta_wI & A^\mathsf{T}\\
A & -\delta_cI
\end{bmatrix}
\begin{bmatrix}\Delta z\\\Delta y\end{bmatrix}
=\mathrm{rhs}.
$$

$H$ 是拉格朗日函数 Hessian，$G$ 是不等式 Jacobian，$A$ 是等式 Jacobian。实现使用解析导数，并根据分解枢轴符号调整正则化。

原变量共 $3N-2$ 个，等式乘子共 $2N$ 个，凝聚后的系统维度为 $5N-2$。变量交错排列为：

~~~text
h0, y1_0, y2_0,
v1, a1, h1, y1_1, y2_1,
v2, a2, h2, y1_2, y2_2, ...
~~~

每个区间只耦合相邻节点，形成半带宽为 6 的矩阵。BandedSQD 使用无选主元的带状 LDLᵀ 分解，固定带宽下，每次分解的计算量随区间数近似线性增长。

线搜索采用 IPOPT 风格的约束违反量与 barrier 目标 filter，必要时复用分解做一次二阶修正。它不是 Mehrotra predictor-corrector 算法。默认冷启动最多 120 次迭代，warm polish 最多 80 次。

### 6.4 时间中点几何刷新

加减速运动中，时间中点对应的路径参数通常不等于 $(u_i+u_{i+1})/2$。单次 IPM 子问题固定中点几何导数，求解后用当前三次时间律更新：

$$
u_{m,i}=u_i+\frac12v_ih_i+\frac{5a_i+a_{i+1}}{48}h_i^2.
$$

实现将其限制在区间内部，最多进行 4 次固定点刷新与重求解；相对区间长度的中点变化不超过 $10^{-3}$ 时停止。刷新后的求解失败则恢复此前状态。

## 7 审计与自适应加密

[evaluate_1khz](../src/lite6_studio_planner/src/topp_jerk_solver.cpp#L2204) 在优化之外检查以下内容：

1. 分析每段二次路径速度的内部最小值，检查是否出现倒退。
2. 在每段时间比例 0、0.25、0.5、0.75、1 处检查约束，并考虑段端点的单侧几何信息。
3. 额外检查路径加速度过零处的解析标量速度峰值。
4. 在所有 1 ms 输出点检查解析关节速度、加速度和 jerk，以及可选 TCP 速度、加速度。
5. 检查相邻输出加速度的差分 jerk：

   $$
   j_{\mathrm{disc},k}=
   \frac{|\ddot q_k-\ddot q_{k-1}|}{0.001}.
   $$

优化阶段使用上限的 0.996，审计阶段使用 0.999。若出现违规，选取各违规区间内最严重的位置插入节点；违规点距离段边缘不足区间长度的 20% 时，还会补充区间中点。

新节点通过二分旧三次 $u(t)$ 恢复对应的时间、速度和加速度，并继承父区间的等式乘子，随后热启动下一轮 IPM。

| 参数 | 实际含义 |
| --- | --- |
| kMaxCollocationRefines = 12 | 外层最多 12 轮求解与审计 |
| kMaxRefinedGrid = 1400 | 加密前检查的区间数停止阈值；一次批量插点可能使结果超过该值 |
| kMaxDurationSec = 300 | 单次 TOPP 轨迹时长上限 |
| kMaxProgramSamples1kHz = 180000 | 编译器的整程序采样预算，独立于 TOPP 时长上限 |

额度耗尽且仍有违规时返回失败，并报告速度、加速度、jerk 的最大比例。通过后将终点时长向上取整到 1 ms，并以静止端点输出。

这些检查覆盖有限采样点，不能证明所有连续时刻均满足关节或 TCP 上限。标量路径单调性的解析检查也不能替代其他连续时间约束的证明。

## 8 输出与失败处理

SampledTrajectory1kHz 保存每个输出点的 time_sec、path_u、六轴 q、dq、ddq，以及源指令位置。输出结构不保存 jerk 数组；jerk 用于约束和验证。

编译器随后在 verify_sampled_trajectory_1khz 中检查有限值、关节位置和运动限值，按调用设置检查奇异性，并进行 Coal 碰撞检查。populate_execution_block 把结果装入刚性 JointTrajectory 或阻抗轨迹目标。碰撞检查不是 TOPP 内点法的一部分；仅改变时间不能绕开既定几何路径上的碰撞。

IPM 的 converged 和 kkt_optimal 是不同标志。正常收敛要检查等式、不等式、对偶和互补残差。线搜索停滞或达到迭代上限时，若解已接近原始可行，代码允许通过等式投影修整后接受：

$$
\mathrm{eq\_inf}\le10^{-8},\qquad
\mathrm{ineq\_inf}<3\times10^{-3}.
$$

这时 converged 为真而 kkt_optimal 为假。它仍需通过外层 0.999 余量的区间与 1 kHz 审计，编译器还会保留 WARN_TOPP_SUBOPTIMAL，携带回退原因及残差。

求解失败产生 ERR_TOPP_SOLVER；合作式取消产生 ERR_CANCELLED。取消检查覆盖入口、外层轮次、IPM 迭代和采样循环等位置，不是任意指令级的即时中断。

纯位置关节 MovePVA 因样条位置过冲而改用 JointPVASolver，是进入 TOPP 前的几何检查分支，不是所有 TOPP 失败时的通用回退。

## 9 配置与简单约束示例

当前 [kinematic_limits.yaml](../src/lite6_kinematics/config/kinematic_limits.yaml#L1) 的上限如下。配置中的加速度是仿真调参值。

| 对象 | 速度 | 加速度 | jerk |
| --- | --- | --- | --- |
| 关节 1 至 6 | 均为 3.14 rad/s | 依次为 8、6、10、16、18、20 rad/s² | 均为 200 rad/s³ |
| TCP 平移 | 1 m/s | 3 m/s² | 未设置 |
| TCP 旋转 | 2.5 rad/s | 5 rad/s² | 未设置 |

MotionOptions 默认速度比例为 0.5，加速度比例为 0.5，jerk 比例为 1.0。各项分别缩放相应上限，不是统一拉伸一个固定轨迹。阻抗规划还将关节速度上限封顶为 2.7 rad/s。

例如，考虑关节 1 的线性路径 $q_1(u)=q_{1,0}+u$，其他关节不动，则 $q'_1=1$、$q''_1=q'''_1=0$，有：

$$
\dot q_1=v,\qquad \ddot q_1=a,\qquad \dddot q_1=j.
$$

默认比例下，运动上限为 1.57 rad/s、4 rad/s² 和 200 rad/s³；再计入优化余量 0.996，内部约束分别为 1.56372 rad/s、3.984 rad/s² 和 199.2 rad/s³。

这个例子说明时间参数约束如何对应关节约束。真实多关节曲线还包含曲率项，并受所有关节共同约束；Studio 中单段关节运动通常直接走 S 曲线分支。

## 10 最优性与连续性的边界

时间最优是目标函数。该实现尝试求解给定几何路径上受运动学约束的快速时间律，但存在三项具体边界：

- 中点几何在每个 IPM 子问题内冻结，并通过有限次外层刷新更新。KKT 条件针对求解的离散子问题。
- 审计基于有限采样，不能认证连续时间约束界，也不能证明全局最优。
- 可行的次优结果允许带 WARN_TOPP_SUBOPTIMAL 输出。

几何路径 C³ 表示相对于 $u$ 的三阶导数连续。时间律采用分段常标量 jerk，在精确等式关系下，$u,\dot u,\ddot u$ 连续，$\dddot u$ 可在区间交界跳变；复合后的关节时间轨迹通常为 C²，不保证整体 C³。

TOPP 没有引入力矩、电机功率、力矩变化率或负载动力学约束，也没有 TCP jerk 上限。后续 CTC 逆动力学控制和力矩饱和保护并不会使这次时间优化自动成为动力学受限 TOPP。

## 11 现有测试与进一步阅读

[JointCompositePathAndToppJerkSolverModes](../src/lite6_tests/test/test_geometry_topp_collocation.cpp#L420) 覆盖关节平滑路径、分段运动比例、1 ms 时间间隔、路径参数单调、位置与原路径一致、关节限值、差分 jerk 和静止端点。

同一测试从第 581 行起构造笛卡尔路径及关节 IK 样条，用输出关节位置的 FK 差分检查 TCP 平移与旋转速度、加速度。从第 641 行起检查取消和单次 IPM 迭代限制：求解器必须失败或对接受的次优结果给出警告。

这些断言主要验证路径一致性、约束和退出行为，没有与已知全局最优时间基准比较。完整技术报告的对应内容位于 [LaTeX 源文件第 1115 行](six_axis_robot_technical_document.tex#L1115)，包含网格、RA、FIR、三阶转录、带状 IPM 与验收流程。

## 12 在线使用与实时控制

当前实现支持在系统运行期间按事件触发规划。Studio 在编译请求中生成完整轨迹，在暂停恢复和柔顺接触导致起始位置偏移后，也会重新规划，再将新轨迹发给控制器。

这类用法属于规划层的在线计算。它不等于在每个 1 ms 控制周期内重新执行 TOPP。控制器按时间索引已生成的 PVA 样本，并保持最近到期的样本，见 [trajectory_execution.cpp 第 888 行](../src/lite6_controllers/src/trajectory_execution.cpp#L888)。

| 使用场景 | 当前实现的适用性 |
| --- | --- |
| 用户发起新运动后，先规划再执行 | 支持，需允许规划等待时间 |
| 暂停并停稳后，对剩余路径重新计时 | 已有调用流程 |
| 柔顺运动结束后，根据实际位置重规划 | 已有调用流程 |
| 移动过程中从非零速度和加速度无缝接入新路径 | 现有 TOPP 接口不足，需要扩展边界条件与拼接 |
| 在 1 kHz 控制回调内每周期完整求解 | 当前实现不适用，也没有硬实时截止保证 |

公共 solve 接口没有初始速度、加速度参数。求解器内部固定 $v_0=a_0=v_N=a_N=0$，所以不能直接把运动中的任意状态当作新 TOPP 轨迹起点。扩展为移动状态重规划时，还需要使新路径切向和曲率与初始关节速度、加速度兼容。

运行期重规划在 Studio worker 线程中执行，见 [studio_planner_node.cpp 第 1392 行](../src/lite6_studio_planner/src/studio_planner_node.cpp#L1392) 和第 1458 行。整个编译服务具有 45 s 的合作式超时，而恢复重规划的取消回调主要检查会话及调度状态；45 s 既不是正常 TOPP 计算耗时，也不是每次重规划已有的统一 deadline。

带状分解降低了单次 Newton 求解的成本，但 IPM 迭代、线搜索、几何中点刷新、网格加密和动态内存分配仍会使总耗时变化。每轮审计还随轨迹运动时长增加，至少需要遍历约 $1000T$ 个采样点，不能只根据网格数量估算整次规划延迟。

若要用于有响应预算的在线规划，应在非控制线程执行，设置墙钟取消条件，保留可继续执行或安全停止的轨迹，并测量代表性工作负载的延迟分布。当前单次求解内的热启动主要用于中点刷新和加密，并没有公开跨多次 solve 调用复用上一解的接口。

## 13 与官方 TOPPRA 的同机耗时比较

### 测试环境和计时范围

2026 年 12 月 7 日，在 Intel Core i5-14600KF、Ubuntu 20.04 WSL2、GCC 9.4、Eigen 3.4 环境下，直接编译未修改的项目 topp_jerk_solver.cpp，并与官方 TOPPRA 0.6.11 的 C++ 实现比较。官方源码提交为 8a2a9252e42089f1082d8d5d69b9852f32d0b338，使用 Seidel 求解器与 Interpolation 离散方式。

两侧使用 Release 优化并固定在逻辑 CPU 2，串行测量；各配置预热 3 次，再测量 20 次。项目编译选项与其规划器 Release 设置相符，包括 -O3、-DNDEBUG、-fno-math-errno、-ffp-contract=fast 和 -mtune=native；官方库及 harness 使用 -O3、-DNDEBUG。

两侧输入相同六关节解析路径、相同有效速度和加速度上限，不包含 IK、奇异性、碰撞或 ROS 通信。项目侧测量完整 TOPPJerkSolver::solve，包括默认自适应网格、jerk 优化、内部审计及 1 kHz 输出。官方侧分别记录：

- 核心求解时间，即 computePathParametrization(0,0)。
- 含输出时间，即新建约束和算法、核心求解、ConstAccel 构造与验证、约 1 ms 间隔的 PVA 输出，以及有限值、速度、加速度和差分 jerk 统计。

官方侧没有添加 jerk 约束或额外平滑，其固定网格也不等同于项目自适应网格。因此，下表比较的是两种具体配置的处理成本，不能解释为同约束、同网格的算法速度排名。完整 ROS 规划和编译延迟还需计入这里排除的步骤。

### 路径和约束

两条路径均为 $u\in[0,1]$。直线路径为 $q=b+du$，曲线路径为：

$$
q=b+du+c\sin(2\pi u),
$$

其中：

~~~text
b = [0, 0.35, 1, 0, 0.65, 0]
d = [1, 0.5, -0.4, 0.6, -0.3, 0.4]
c = [0.12, -0.08, 0.10, -0.05, 0.06, -0.04]
~~~

两侧有效速度上限均为 $1.57\times0.996$ rad/s，加速度上限为 $[4,3,5,8,9,10]\times0.996$ rad/s²。项目侧还施加 $200\times0.996$ rad/s³ 的内部 jerk 上限和零端点加速度条件。官方 TOPPRA 只指定起终点路径速度为零。

### 项目完整求解耗时

| 路径 | 中位数 ms | P95 ms | 本次最大值 ms | 成功次数 | 次优警告 | 输出轨迹时长 s |
| --- | --- | --- | --- | --- | --- | --- |
| 直线 | 21.638 | 22.274 | 23.071 | 20 / 20 | 0 | 1.053 |
| 曲线 | 7.201 | 7.682 | 7.847 | 20 / 20 | 0 | 1.429 |

P95 按排序后位置 $(n-1)\times0.95$ 作线性插值。本次曲线比直线快，说明总时间还取决于内点法的收敛和活跃约束，不能从几何曲率单独推断延迟。

### 官方 TOPPRA 耗时

下表 N 是固定区间数，节点数为 N + 1。每行均为 20 次有效返回。

| 路径 | N | 核心求解中位数 ms | 含输出中位数 ms | 含输出最大值 ms | 输出轨迹时长 s |
| --- | --- | --- | --- | --- | --- |
| 直线 | 64 | 0.0506 | 0.1890 | 0.2455 | 1.032060 |
| 直线 | 256 | 0.1466 | 0.3159 | 0.3416 | 1.032005 |
| 直线 | 1000 | 0.5557 | 0.7755 | 0.8912 | 1.032001 |
| 曲线 | 64 | 0.0850 | 0.2733 | 0.3021 | 1.414248 |
| 曲线 | 256 | 0.2676 | 0.4908 | 0.7820 | 1.408804 |
| 曲线 | 1000 | 1.0097 | 1.3261 | 1.9244 | 1.407296 |

以 N = 256 的官方含输出结果为参照，项目完整求解的中位耗时分别约为其 68.5 倍和 14.7 倍。这些倍数只适用于本次两条路径及上述计时范围，不能外推为所有任务的固定倍数。

标准 TOPPRA 处理一阶和二阶约束；当前项目在二阶 RA 之后增加了三阶 NLP、中点刷新和约束审计。官方接口和作者讨论可参见 [TOPPRA 文档](https://hungpham2511.github.io/toppra/) 与 [jerk 限制讨论](https://github.com/hungpham2511/toppra/issues/133)。

在 N = 256 的这组输出中，官方二阶结果的最大采样差分 jerk 分别为 200 rad/s³ 的约 11.18 倍和 29.74 倍。差分使用实际相邻采样间隔，未人为加入轨迹外部静止状态的加速度跳变。这是有限采样统计，不是连续时间 jerk 上界；也不作为官方二阶算法的失败条件。

曲线 N = 64 的采样加速度约为其更紧的 0.996 内限的 1.001243 倍，但仍低于未乘数值余量的运动上限。该数值也说明比较离散时间优化时，需要保留采样误差及约束定义。

### 对在线使用的含义

两条测试路径的项目完整求解中位数约为 7 至 22 ms，适合评估为允许规划等待的任务级在线计算；直线用例已经超过 10 ms 和 20 ms 周期，不能据此承诺 100 Hz、50 Hz 持续重规划，更不满足每 1 ms 完成求解的要求。

这些测试没有锁定 CPU 频率，也没有覆盖完整工作空间、长路径、极限 jerk、复杂 blend、IK 或碰撞负载。20 次观测的最大值和 P95 均不构成实时最坏耗时保证。

原始计时数据、两侧 C++ harness 和重现命令保存在 [性能基准材料](benchmarks/topp_runtime/README.md)。其中 project_results.tsv 含预热记录和 40 条正式测量，toppra_results.csv 含 120 条正式测量。

## 14 IRB2400 复杂笛卡尔曲线实验

进一步的 [IRB2400 对照实验](benchmarks/irb2400_cartesian/README.md) 使用 IRB2400-12/1.55 模型与此前种子 42 的三叶结、变径螺旋、三维李萨如几何。双方共享同一连续 IK 关节样条，比较关节与 TCP 的速度、加速度、jerk、约束利用率、求解耗时和真实端到端耗时，并保存原始时序数据、节点跳变审计及图表。
