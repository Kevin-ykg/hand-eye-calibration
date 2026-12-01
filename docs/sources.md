# 数据、资料与复现

## 默认实拍样例

- 眼在手上的 KUKA-1 来自 Ali 等人的 RWHE-Calib。30 张 Basler 实拍图与 KUKA 位姿按同号配对。[KUKA-1 导入说明](../data/import-examples/KUKA-1/README.md) · [作者论文](https://www.mdpi.com/1424-8220/19/12/2837)
- 眼在手外的 ChArUco 来自 ROS-Industrial 的固定相机示例。16 张 AVT Mako 原图与标定板安装端在机器人基座中的位姿同号配对。[ROS-Industrial 导入说明](../data/import-examples/ROS-Industrial-ChArUco/README.md)

## 历史样例 · 眼在手上 Koide

- Kenji Koide、Emanuele Menegatti，《General Hand-Eye Calibration Based on Reprojection Error Minimization》，2019，DOI 10.1109/LRA.2019.2893612。该预印本保留在线入口，下载时作者站点连接超时。[作者预印本](https://staff.aist.go.jp/k.koide/assets/pdf/icra2019.pdf) · [作者上传的在线全文](https://www.researchgate.net/publication/330203242_General_Hand-Eye_Calibration_Based_on_Reprojection_Error_Minimization)
- 原始数据 DOI 10.25430/researchdata.cab.unipd.it.00000122，许可 CC BY 4.0。解包到 `data/koide/st_handeye_eval`。标定与验证图均按三位 ID 对应 `NNN_image.jpg` 和 `NNN_pose.csv`。CSV 内容以空白分隔。末端到基座，平移原单位为米。保留 `camera_info.yaml` 和独立四视图标注。[数据和许可](https://researchdata.cab.unipd.it/122/)
- 44 个圆点按 j=0…10、i=0…3 排列，板坐标为 (16j, 32i+16(j mod 2), 0) mm。独立重建图的点在去畸变像素域。[作者标定示例](https://github.com/koide3/st_handeye_graph/blob/master/src/calibrate.cpp) · [作者验证示例](https://github.com/koide3/st_handeye_graph/blob/master/scripts/reconst.py)

## 历史样例 · 眼在手外 METRIC

- Davide Allegro、Matteo Terreran、Stefano Ghidoni，《METRIC—Multi-Eye to Robot Indoor Calibration Dataset》，2023。[论文](https://www.mdpi.com/2078-2489/14/6/314) · [论文的本地 PDF](sources/METRIC-2023.pdf)
- 数据版本 1.1，DOI 10.5281/zenodo.7976757，许可 CC BY 4.0。从 ZIP64 选择 `METRIC dataset/real_data/kinectV2/checkerboard/small_workcell/camera1` 与同级 `GT`。实包内图和机器人位姿按 `0001` 至 `0251` 对应，共 251 组，含论文所述范围之后的 `0251`。图像为 1920×1080。板为 5×4 格，对应 4×3 内角点，方格边长 50 mm。平移输入使用米。参考外参文件为 `gt_cam1.csv`，方向为相机到机器人基座。[数据和许可](https://zenodo.org/records/7976757)
- 可以在工作区用以下命令重取相机序列并校验归档成员 CRC：

  ```powershell
  python tools/metric_subset.py --sequence "METRIC dataset/real_data/kinectV2/checkerboard/small_workcell" --camera camera1
  ```

Koide 和 METRIC 的历史样例目录均含 `pairs.csv`。在工作区运行 `python tools/sample_manifest.py` 可核对同编号图像与位姿，并重新生成清单。

## 用于手动导入的 Cal2

JonesCVBS 的 Cal2 提供 31 组 640 × 480 实拍棋盘图像与末端位姿矩阵。导入时可按照片编号将米制矩阵整理为行优先 CSV。板规格为 4 × 7 个内角点、格长 33 mm。下载版本、校验值、填写示例与逐帧结果见本地说明。[原始数据](https://github.com/JonesCVBS/HandEyeCalibration-using-OpenCV/tree/007642f518a0c7b5c633e4804aaf4e2c8528f4fb/Cal2)

## 仅相机标定的实拍图库

Udacity 在 CarND Advanced Lane Lines 课程仓库中公开了 20 张棋盘照片。本项目原样保存其中 13 张同分辨率的合格 JPEG，划分为标定与验证两组。两组均来自同一相机序列，训练和观察均从「导入图像与位姿」开始。[原作者图像目录](https://github.com/udacity/CarND-Advanced-Lane-Lines/tree/91b080357290da37f533e2d0832f601c3e770d51/camera_cal) · [本地导入说明和指标](../data/import-examples/Udacity-chessboard/README.md)

OpenCV 4.12.0 的双目清单提供 13 张左相机棋盘原图。本地另存有用其中 12 张估计的参考参数，供复查既有的 left12 对照。[官方清单](https://github.com/opencv/opencv/blob/4.12.0/samples/data/stereo_calib.xml) · [本地原图与参考参数说明](../data/import-examples/OpenCV-left/README.md)

## 算法参考

- [OpenCV 4.12 标定、PnP 和手眼外参接口](https://docs.opencv.org/4.12.0/d9/d0c/group__calib3d.html) · [离线 HTML](sources/OpenCV-4.12-calib3d.html)
- [OpenCV 4.12 Windows 二进制、源代码和许可](https://github.com/opencv/opencv/releases/tag/4.12.0)

