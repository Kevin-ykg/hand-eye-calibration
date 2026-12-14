# 手眼标定工作台 3.0

两款独立的中文 Windows x64 应用。加载实拍样例后，沿顶部五步查看相机参数、单帧 PnP、机器人正运动学、手眼刚体矩阵和留出验证。在原图上滚轮缩放、左键拖动，点击板点可追踪它的三维坐标和像素投影。默认的工程模式可用 **一键标定** 直达验证总览，按像素、位置和旋转定位问题帧。勾选教学模式可以先观察预测，再揭示实测。工程文件可保存数据路径和选帧，工位应用能直接使用已求出的正式外参。

| 应用 | 输出方向 | 随附数据 |
| --- | --- | --- |
| 眼在手上 | 相机 → 机器人末端 | RWHE-Calib KUKA-1，30 张 1928 × 1208 的 Basler 实拍棋盘图与位姿 |
| 眼在手外 | 相机 → 机器人基座 | ROS-Industrial，16 张 1600 × 1200 的 AVT Mako 固定相机 ChArUco 实拍图与位姿 |

打开 [EyeInHand.exe](release/EyeInHand.exe) 或 [EyeToHand.exe](release/EyeToHand.exe)。两个程序都从可执行文件的上级目录查找 `data`，复制时将 `release` 和 `data` 保留为同级目录。Windows 需要 .NET 10 Desktop Runtime（x64）和 Visual C++ x64 运行时。

- [3.0 操作速查、项目复盘和验收步骤](docs/v3.md)
- [用两张实拍图走一遍标定](docs/guide.md#五步实拍练习)
- [从拍摄要求到橙圈投影，逐步对照 OpenCV 实现](docs/calibration.md)
- [采集、求解及界面响应实测](docs/performance.md)
- [两套实拍数据的精度对照与改进方向](docs/accuracy.md)
- [构建、运行与调试](docs/guide.md#构建运行与调试)
- [样例、论文及许可](docs/sources.md)
- [导入模板](templates/)
- [工位应用操作手册 · 外参加载、字段填写与夹爪路径预览](docs/workcell.md)
- [用 Udacity 实拍棋盘从零标定相机，10 张训练、3 张独立验证](data/import-examples/Udacity-chessboard/README.md)
- [区分法兰和工具 TCP，填写工具安装矩阵](docs/calibration.md#法兰与工具-tcp)
- [眼在手上默认样例和手动导入设置](data/import-examples/KUKA-1/README.md)
- [眼在手外默认样例和手动导入设置](data/import-examples/ROS-Industrial-ChArUco/README.md)
- [历史眼在手上报告 · Koide](reports/eye-in-hand/report.html)
- [历史眼在手外报告 · METRIC](reports/eye-to-hand/report.html)

`release/` 是集中分发用的副本，由 `tools/stage-release.ps1` 从两个项目的 Release 编译输出复制而来，两款程序共用一套 OpenCV DLL。开发时也可直接启动 [EyeInHand 的编译输出](app/EyeInHand/bin/Release/net10.0-windows/EyeInHand.exe) 或 [EyeToHand 的编译输出](app/EyeToHand/bin/Release/net10.0-windows/EyeToHand.exe)。它们会沿父目录查找样例数据。重新编译后需再运行发布脚本才会更新根目录的副本。`templates/` 提供位姿和内参填写模板，`tools/` 用于发布、样例配对、下载与报告复核。

