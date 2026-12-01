# 用 KUKA 眼在手上实拍图验证标定

这是眼在手上工作台的默认样例。打开应用后点击「加载实拍样例」，也可通过「导入图像与位姿」手动加载。这套实拍序列来自 Ali 等人的 RWHE-Calib，机器人为 KUKA KR16L6-2，共 30 张 1928 × 1208 照片。[原始数据](https://github.com/ihtishamaliktk/RWHE-Calib/tree/610a412fdfe32850cc619359f121a2b063563a3e/Datasets/kuka_1) · [论文表 1](https://www.mdpi.com/1424-8220/19/12/2837#table_body_display_sensors-19-02837-t001)

| 导入项 | 填写 |
| --- | --- |
| 图像目录 | 本目录的 [images](images/) |
| 位姿 CSV | 本目录的 [poses.csv](poses.csv) |
| 内参 | 留空，由标定组估计 |
| 位姿 | 4×4 行优先矩阵，平移单位选米，方向选末端 → 基座 |
| 板规格 | KUKA-1 棋盘 · 28 × 17 · 20 mm |

点击「加载」后应显示 30 组配对。在第一步估计内参，选择帧 03 的「原图 ↔ 正式去畸变」比较长棋盘行。点击「一键标定」后在第五步查看 6 张留出帧。此序列的光学畸变温和，棋盘覆盖范围大，适合检查细微的变直效果及手眼链的共同表现。需要肉眼明显的变直效果，可以对照 [OpenCV 实拍棋盘](../../../reports/optics-check/opencv-left12.jpg)。该对照使用单独的相机照片。

## 本机工作台实测

24 张训练图和 6 张留出图全部通过检测和朝向校验。训练图的角点凸包占画幅约 74.9%。训练组拟合五参数，重投影 RMS 为 0.136 px。六张留出图的棋盘行列直线偏差 RMS 从 0.242 降至 0.097 px。直线偏差按每行、每列各自拟合直线，统计内角点到直线的垂距。每组分别在原图与校正坐标中拟合，留出帧均未参与内参估计。[帧 03 原图与校正](../../../reports/optics-check/kuka-03.jpg)

同一批留出帧的手眼链预测误差 RMS 为 2.44 px，预测板与单帧 PnP 板的原点间距 RMS 为 2.06 mm，相对旋转角 RMS 为 0.074°。三项最大值分别为 3.78 px、3.63 mm 和 0.125°。[工作台正式报告](../../../reports/kuka-1/report.html) · [逐帧记录](../../../reports/kuka-1/frames.csv)

图像按字节保留自上游版本 `610a412fdfe32850cc619359f121a2b063563a3e`，已逐张核对 Git 对象校验值。CSV 的 01～30 行分别对应上游 `RobotPosesVec.txt` 的第 1～30 行，按原精度保留矩阵。作者的代码把行优先矩阵解释为末端在基座中的位姿。[作者的位姿读取实现](https://github.com/ihtishamaliktk/RWHE-Calib/blob/610a412fdfe32850cc619359f121a2b063563a3e/poserRepresentationConformability.m)
