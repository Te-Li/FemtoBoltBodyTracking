# Femto Bolt 运动指标后处理

本目录读取录制器生成的 `device_timestamp_us,unix_timestamp_ms,bodies_json`
CSV，完成关节数据清洗、Butterworth 低通滤波、八项运动指标计算和绘图。

## 安装

建议使用 Python 3.9 或更高版本：

```powershell
cd post_processing
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## 运行

```powershell
python motion_analysis.py `
  ..\..\testdata\0821indicator_test_20260820_164758.csv `
  --output output\0821indicator_test
```

默认按单人场景处理：忽略 SDK Body ID 的变化，把同一文件中逐帧检测到的人体拼接为
一个逻辑受试者。一帧只有一个人体时直接采用；同帧出现多个候选人体时，优先选择
PELVIS 与上一有效帧距离最近的候选，并使用有效关节置信度和该 ID 的总出现次数作为
次级判据。短暂漏识别仍按下述规则插值，较长中断前后的轨迹不会直接连接。
`metrics.json` 会记录所有来源 ID、各 ID 入选帧数、ID 切换帧和同帧多人体次数。
如需复现旧行为或调试某个原始轨迹，可通过 `--body-id 11` 强制只分析指定 SDK ID。

## 处理约定

- CSV 总时长超过 180 秒时，默认只保留按设备时间戳确定的最后 180 秒，再执行人体
  ID 合并、数据清洗、滤波、指标计算和绘图。原始帧数、原始时长、分析窗口起点及
  实际分析时长写入 `metrics.json`。可通过 `--analysis-duration-s` 调整窗口长度。
- 仅使用 `confidence >= 2 (MEDIUM)` 的关节；可用 `--min-confidence` 调整。
- 先以七帧局部中位数和 MAD 排除明显位置离群点，再线性插值不超过 0.2 秒的短缺口。
- 使用四阶、3 Hz、零相位 Butterworth 低通滤波，不会引入时间延迟。
- 上、下肢轨迹默认表示在 PELVIS 坐标系中的位置：先减去 0 号关节点位置，再用
  PELVIS 四元数旋转到其局部坐标轴。如果四元数不可用，该帧退化为只减去 PELVIS
  平移；退化帧数写入 `metrics.json`。轨迹图采用 X-up 显示：原始 X 分量绘制在
  图像竖直轴，两个水平绘图轴依次为原始 Y、Z；数据值和距离计算不受影响。图中还会
  用低透明度细线绘制每一帧的父子关节连接；上肢连接包含锁骨中继节点，下肢连接包含
  PELVIS，但这些辅助节点不计入上、下肢主轨迹指标。
- 上肢、下肢运动距离和重心轨迹长度直接统计 CSV 实际录制时段内的逐帧位移和，
  不按固定时长放大或缩小，单位为 `mm`。
- 下肢运动丰富度分别对双侧踝、膝、髋六个关节计算后取平均。每个关节先计算：
  姿态覆盖度 `C`（局部坐标轨迹的平均 k 近邻距离）、非周期性
  `N = 0.6 × 频谱熵 + 0.4 × (1 - 最大周期自相关)`，以及突变程度
  `J_normalized = J / (J + J_ref)`；最后计算
  `Richness = 100 × (0.35C + 0.35N + 0.30J_normalized)`。为支持不同身高受试者比较，
  k 近邻距离先除以双侧腿长中位数，再按 `C = C_raw / (C_raw + C_ref)` 映射到
  0～1。默认 `k=5`、`C_ref=0.05` 个腿长、`J_ref=10` 个事件。突变事件是在
  Butterworth 滤波后，以加速度模长超过“中位数 + 3×MAD”的连续区间计数；连续
  多帧超过阈值只算一次事件。上述参数均可通过 `--richness-*` 选项固定，跨受试者
  比较时应保持一致。
- 0 号关节点作为重心代理，并非人体质量分布计算得到的真实质心。
- 重心速率变异性按不重叠 5 秒窗口计算，`CV = 样本标准差 / 平均速率 × 100%`。
- 轨迹复杂度按照 `轨迹复杂度计算步骤.txt` 计算：将 0 号关节点投影到深度相机
  X-Z 平面，对每个连续有效轨迹段使用 MDL 提取拐点，连接相邻拐点后，累加相邻
  向量对的 `θ × l`，其中 `θ = arccos((v1·v2)/(|v1||v2|))`，单位为弧度；
  `l = max(|v1|,|v2|)/min(|v1|,|v2|)`，是较长段与较短段的长度比。单个受试者的
  复杂度为所有相邻向量对贡献的总和；当前程序每次只分析一个 Body ID，因此论文中
  跨多条轨迹取平均的 `TC` 在此等于该受试者的 `C1`。识别缺口两侧不会相连。
  分数会随有效转折数量增加，但长度比消除了毫米单位。MDL 使用 1 mm 编码精度，
  可用 `--trajectory-mdl-advantage` 提高
  新增拐点所需的证据阈值。
- Alpha Shape 的 `world` 模式实际使用 Azure Kinect 深度相机坐标，并非经过地面标定的
  房间世界坐标。降采样前沿 SDK 定义的 31 条父子骨段等距补点，
  默认最大间距为 30 mm，可通过 `--bone-sample-spacing-mm` 修改；然后按 30 mm 体素
  降采样，最多保留 120000 个点，并使用默认 100 mm 的四面体外接球半径构建
  Alpha Shape。骨段补点可减少长骨段之间的空白，但结果仍是零厚度
  骨架的扫掠包络，不包含真实肢体厚度。该指标对补点间距、`--voxel-mm` 和
  `--alpha-radius-mm` 较敏感，跨受试者比较时必须固定相同参数。使用
  `--volume-frame body` 可改为 PELVIS 坐标。
- 总转身量是两肩连线与传感器竖直轴构造的水平前向向量，相对传感器 Z 轴的逐帧
  角度变化绝对值之和，单位为度。

## 输出

- `metrics.csv`：八项核心指标。
- `metrics.json`：指标、参数、Body ID、有效帧数和中间统计。
- `window_velocity.csv`：每个 5 秒窗口的平均速率、标准差和 CV。
- `turning_angle.csv`：前向角度时间序列。
- `upper_limb_trajectories.png`、`lower_limb_trajectories.png`：自身坐标系轨迹。
- `center_trajectory.png`：0 号关节点深度相机坐标轨迹。
- `trajectory_complexity.png`：原始平面轨迹和 MDL 特征折线。
- `trajectory_complexity.csv`：每对相邻 MDL 向量的弧度夹角、长度比和复杂度贡献。
- `lower_limb_richness.csv`：六个下肢关节各自的 C、N、J 分量及综合丰富度。
- `center_speed.png`：重心速率曲线和每 5 秒窗口均值。
- `swept_volume_alpha_shape.png`：身体扫掠体积三维 Alpha Shape。

深度相机坐标图采用官方方向显示：X 向右、Y 向下、Z 向前。为了在 Matplotlib
三维图中体现这一点，水平绘图轴为 X、Z，竖直绘图轴为 Y 且正方向向下。

查看全部参数：

```powershell
python motion_analysis.py --help
```

正式分析的默认体积参数等价于：

```powershell
--bone-sample-spacing-mm 30 --voxel-mm 30 --alpha-radius-mm 100 --max-alpha-points 120000
```

三个参数都可以在命令行中显式覆盖。

## Alpha Shape 参数敏感性比较

正式确定统一半径前，可在同一份预处理点云上比较多个固定半径：

```powershell
python alpha_sensitivity.py `
  ..\..\testdata\0821indicator_test_20260820_164758.csv `
  --radii-mm 80 100 120 150 `
  --bone-sample-spacing-mm 30 `
  --voxel-mm 30 `
  --output output\alpha_sensitivity
```

程序输出四张独立曲面图、`alpha_shape_comparison.png` 并排图、
`volume_alpha_curve.png` 体积–Alpha 曲线，以及包含体积、体积变化率、表面连通
分量数和最大连通分量占比的 CSV/JSON。跨受试者比较时，
应根据代表性样本确定参数后，对所有受试者固定相同的半径和体素尺寸。

运行单元测试：

```powershell
python -m unittest -v test_motion_analysis.py
```
