# OpenCV 左相机棋盘图库

打开「导入图像与位姿」，选择「仅相机标定 · 图像」，图像目录选本目录的 images，板型选棋盘格、9 × 6 内角点，格长可留空。内参留空可估计 K、D。要复查以 left12 为留出图的已有参考对照，导入 camera-reference.json 后在左侧选 left12。要从零估计并同时使用独立留出图，可使用 [Udacity 分组图库](../Udacity-chessboard/README.md)。[原始 left12](images/left12.jpg) · [校正前后对照](../../../reports/optics-check/opencv-left12.jpg)

| 项目 | 内容 |
| --- | --- |
| 图像 | OpenCV 4.12.0 官方双目样例中的 13 张左相机原图，640 × 480 px，编号 01–09、11–14。官方清单跳过了 10。 |
| 棋盘 | 9 列 × 6 行内角点，共 54 点。参考计算以一格为长度单位，未采用实物格长或机器人位姿。 |
| 标定组 | 除 left12 外的 12 张图。参考参数由本项目离线计算。 |
| 观察帧 | left12 单独留出，用于观察去畸变后的棋盘直线。 |

参考计算使用 OpenCV 4.13 的 `findChessboardCorners` 在原始分辨率检测，`cornerSubPix` 用 5 × 5 半窗口精化，`calibrateCamera` 联合估计 fx、fy、cx、cy 与 k1，其余畸变项固定为零。训练重投影 RMS 为 0.219 px。在 left12 上分别对每行、每列的检测角点拟合直线，合并点到相应直线的垂直距离，RMS 由 0.802 px 降到 0.130 px。这个数值描述留出棋盘区域内的直线性。[参考 K、D](camera-reference.json)

新版相机模式加载整个 images 目录时，**13 张均通过板点检测与内部格核验**。旧版的 left03 和 left05 都能检测到完整内角点，外圈采样点经单应矩阵外推后分别在棋盘右上和右下角越过图像边界。新版使用相邻实测内角点围成的方格验证黑白对比。画面边带覆盖的采集提示仍适用。用全部 13 张估计时，left12 属于训练帧。

图片取自 OpenCV 官方仓库 4.12.0 标签，保持原始 JPEG。库内还保留有 OpenCV 的许可文本。[官方清单](https://github.com/opencv/opencv/blob/4.12.0/samples/data/stereo_calib.xml) · [原图目录](https://github.com/opencv/opencv/tree/4.12.0/samples/data) · [OpenCV 许可](../../../docs/sources/OpenCV-LICENSE.txt)
