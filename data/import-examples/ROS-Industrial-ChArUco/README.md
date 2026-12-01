# ROS-Industrial 固定相机实拍样例

这是眼在手外工作台的默认样例。打开应用并点击「加载实拍样例」，再点击「一键标定」。相机是固定的 AVT Mako Gig-E，ChArUco 板装在机器人腕部。上游配置设为 `static_camera: true`，示例程序把同一编号的机器人位姿作为标定板安装端的位姿。[原始样例](https://github.com/ros-industrial/industrial_calibration/tree/c275104eef312ec5a5e07d4e228d6e9e1038f1e4/examples/data/test_set_charuco) · [作者代码](https://github.com/ros-industrial/industrial_calibration/blob/c275104eef312ec5a5e07d4e228d6e9e1038f1e4/examples/extrinsic_hand_eye.cpp) · [许可](LICENSE)

## 手动导入

| 字段 | 填写 |
| --- | --- |
| 图像目录 | 本目录的 [images](images/) |
| 位姿 CSV | [poses.csv](poses.csv) |
| 位姿格式、单位及方向 | 行优先 4 × 4 矩阵，平移为米，末端 → 基座 |
| 板规格预设 | ROS-Industrial ChArUco · 4 × 6 · 36.195 mm |
| 内参 | 留空，由标定组重估 K、D |

板为 5 × 7 个方格，24 个内角点，格长 36.195 mm。标记边长为 18.256 mm，字典为 DICT_6X6_250。工作台以角点 ID 0 为板坐标原点。程序先检测完整的棋盘内角点，再用已解码的标记核对点序。这样即使少数标记读不出，仍可定位完整棋盘，同时保持所有帧的板原点一致。

16 张原始 PNG 保留原像素与字节，编号补零为 00–15。图像、原始位姿及 [上游配置](upstream-cal_data.yaml) 均已与固定版本的 Git 对象哈希核对。CSV 保留编号和米制平移，把上游 `qx,qy,qz,qw` 四元数转换为旋转矩阵。默认按位姿分组留出 02、07、12，另外 13 张估计内参和手眼变换。上游的外参初值用于其示例优化流程，工作台直接从实拍图和机器人记录求解。

## 与旧样例的取舍

这组样例把更多可辨认的板点分布到画面左、右和上方，所有照片都拍到可用于求解的完整内角点。原生分辨率 1600 × 1200，旧 METRIC Kinect 序列为 1920 × 1080。两者的有效靶板成像尺寸和空间覆盖见 [默认样例实测对照](../../../docs/accuracy.md#默认样例实测对照)。这套数据在下边带与个别较软的图像上仍会显示采集提醒。
