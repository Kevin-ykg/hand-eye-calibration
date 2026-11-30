# 手眼标定工作台

两款独立的中文 Windows x64 应用。加载实拍样例后，沿顶部五步查看相机参数、单帧 PnP、机器人正运动学、手眼刚体矩阵和留出验证。在原图上滚轮缩放、左键拖动，点击板点可追踪它的三维坐标和像素投影。也可以使用 **一键标定**，随后导出外参、逐帧误差和中文报告。

| 应用 | 输出方向 | 随附数据 |
| --- | --- | --- |
| 眼在手上 | 相机 → 机器人末端 | Koide–Menegatti 的 UR5 实拍圆点板和 SPIRIT 四视图 |
| 眼在手外 | 相机 → 机器人基座 | METRIC v1.1 小工作站的 Kinect V2 Camera 1 实拍棋盘 |

打开 [EyeInHand.exe](release/EyeInHand.exe) 或 [EyeToHand.exe](release/EyeToHand.exe)。两个程序都从可执行文件的上级目录查找 `data`，复制时将 `release` 和 `data` 保留为同级目录。Windows 需要 .NET 10 Desktop Runtime（x64）和 Visual C++ x64 运行时。

- [用两张实拍图走一遍标定](docs/guide.md#五步实拍练习)
- [从拍摄要求到橙圈投影，逐步对照 OpenCV 实现](docs/calibration.md)
- [两套实拍数据的精度对照与改进方向](docs/accuracy.md)
- [构建、运行与调试](docs/guide.md#构建运行与调试)
- [样例、论文及许可](docs/sources.md)
- [导入模板](templates/)
- [手动导入另一套实拍数据（Cal2，31 组）](data/import-examples/Cal2/README.md)
- [眼在手上精度报告](reports/eye-in-hand/report.html)
- [眼在手外精度报告](reports/eye-to-hand/report.html)

`release/` 存放可直接运行的发布版本，`templates/` 提供位姿和内参填写模板，`tools/` 用于发布、样例配对、下载与报告复核。运行已经打包的应用只需对应的发布文件和所使用的数据；开发和复现使用上述三个目录。

