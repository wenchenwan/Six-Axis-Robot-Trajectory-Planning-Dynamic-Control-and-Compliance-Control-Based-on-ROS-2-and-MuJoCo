# IRB2400 运动学模型来源

使用 ROS-Industrial `ros-industrial/abb` 固定提交 `45f4769d826cf3ac62a65495f2db67b78b0c81df` 的 **IRB 2400-12/1.55**。这是明确的 12 kg / 1.55 m 子型号，不应标为 10 kg 或 16 kg 版本。[原始 Xacro](https://github.com/ros-industrial/abb/blob/45f4769d826cf3ac62a65495f2db67b78b0c81df/abb_irb2400_support/urdf/irb2400_12_155_macro.xacro) 与 Apache-2.0 许可证保存在本目录。

`irb2400_12_155_kinematic.urdf` 用于六个独立机械臂关节的 FK/IK。相对原文件，只展开空 prefix 宏、移除 visual/collision 网格引用及两个辅助 mimic 连杆支路；`base_link` 至 `tool0` 的全部关节变换、位置限位与速度限值保留。原模型没有惯性，effort=0 是占位，不能据此做真实力矩或碰撞验证。

`source.json` 记录来源 URL、SHA256、关节顺序、原始位置与速度限值。上游没有 A/J 或 TCP 速度/加速度值；实验若使用这些约束，应单独声明其工程设定。`prepare_model.py` 可重新下载缺失的固定版本源文件并生成上述运动学 URDF。

检查过的本地优先来源：`RobotModel` 只有 UR10e CAD；`ABB_Studio/Solution1` 配置 IRB120，`Solution2` 配置 IRB1600，没有 IRB2400。没有使用这些型号替代。

曲线来源为相邻 `curves_reference.json`，从 arm-trajectory-toolbox 的 seed42 三叶结、变径螺旋、李萨如真实公式提取，原始图形未缩放或平移。该 JSON 的 `frame` 与 `parameters` 使用 SI 单位，原参数 u 在 [0,1]；世界 XYZ 为原点与三个正交基向量的线性组合。旧实验的 IRB1600 关节轨迹和限值不可直接视为 IRB2400 结果。
