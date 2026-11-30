# 使用和开发

## 五步实拍练习

打开其中一款应用，点击「加载实拍样例」。眼在手上可先选标定帧 `000`，眼在手外可先选 `0001`。顶部步骤用于导航，右上按钮用于执行当步计算或进入下一步。切换步骤会保留当前帧和点号。图像上滚轮以鼠标位置缩放，按住左键可移动视图，双击恢复适应窗口。「1:1」让一个原图像素对应一个屏幕物理像素。

右侧的「操作与结果」用于查看当前帧和执行计算，「方法与精度」可在加载数据前阅读。图像工具栏的 + / − 以视图中心缩放，放大到 100% 及以上使用最近邻显示像素块。并排图同步缩放。绿点、蓝十字和橙圈的位置始终使用原图像素。切换到去畸变对比时，标记层会收起。

窗口会在指针所在显示器的可用区域内居中。缩窄窗口时，两侧面板随之收窄，右侧说明可滚动。第五步的「方法与精度」提供两个可独立运行的对照及「查看旋转差最大的留出帧」。[计算步骤与坐标实例](calibration.md) · [实拍精度对照](accuracy.md)

1. **相机内参与畸变**。先读「已加载」一列，记下参数文件名、焦距 `fx/fy` 和主点 `cx/cy`。点击「用标定组重算」，再在图像下拉里比较原图与去畸变图，或对比两种参数的去畸变图。金色十字标出对应的主点。展开参与试算的帧，查看总体和逐帧重投影 RMS。样例正式计算使用数据集作者提供的参数；自有数据省略相机参数时，标定组估计值用于后续计算。
2. **单帧 solvePnP**。点击「求解板位姿」，把照片放大后点击一个绿点。右侧会显示板上的三维坐标、相机中的三维坐标和检测像素。蓝色十字是这张图的 PnP 拟合位置。比较绿点与蓝色十字，再查看 `rvec` 如何变成 (R)，以及 `tvec` 如何成为平移列。
3. **机器人正运动学**。先展开实拍记录的原始值，对照程序使用的「末端 → 基座」矩阵。切换至「UR5 教学关节角」，选择第 2 节，拖动 J2 查看局部矩阵和累计矩阵。然后选「法兰与工具」，调工具 Z，观察最终工具原点沿法兰自身的 Z 轴移动。两套实拍样例提供末端位姿矩阵。交互演示使用名义 UR5 模型与教学关节角，工具偏置可以沿法兰坐标轴平移。 [Universal Robots 标准 DH 参数](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)
4. **手眼刚体变换**。求解后选中「相机 → 末端」或「相机 → 基座」矩阵。在三维视图中查看两个坐标系，用「变换原点」验证平移列就是相机原点在目标坐标系中的位置，再用「变换轴上点」查看 (Rp+t)。展开刚体检查，查看 (R^mathsf{T}R) 是否接近单位矩阵、(det R) 是否接近 (+1)。保持左侧选中标定帧，在下方另选一帧，查看该帧对的 (A)、(B) 和 (AX)、(XB) 的差异。
5. **留出帧验证**。眼在手上选 `002`，眼在手外选 `0143`。先看橙圈，再点「显示实测」叠加绿点。点选同一个板点，在右侧读取原图像素距离。三维视图里的预测板和 PnP 板分别使用橙色、蓝色标签，原点间的虚线对应毫米误差，两套轴的相对夹角对应角度误差。METRIC 的 `0143` 帧适合比较像素距离与姿态差。

在 PnP 和留出验证中，展开「蓝十字怎样算出来」或「橙圈怎样算出来」。蓝十字从本帧的 PnP 板位姿出发，直接用 (RP+t) 得到相机中的点。橙圈从已知板点出发，按当前安装方式经过基座、末端和相机，逐节读取变换后的三维坐标。两条链到达相机后使用同样的成像顺序：除以深度 (Z)，施加径向和切向畸变，再用 (K) 算出原图里的 (u,v)。

在下方三维视图中左键拖动旋转，右键拖动或 Shift + 左键拖动平移，滚轮以指针为中心缩放。角点覆盖图支持左键或右键拖动平移、滚轮缩放。双击图面或点「复位视角」可恢复当前视图。切换帧时沿用当前视角与比例，便于检查眼在手上的相机随末端移动、眼在手外的相机相对基座固定。

在眼在手上的 `000` 帧，点击「用标定组重算」，依次选择「正式去畸变 ↔ 原五参数（折返）」和「正式去畸变 ↔ 试算去畸变」，观察右上角海报边缘。14 张训练图的圆心仅覆盖横向 28%～62%、纵向 37%～68% 的范围。五参数拟合的 k3 约为 −8.23，把训练区域以外的图像折回。检测到折返后，程序用同一批点重新估计焦距、主点和 k1，其余畸变项固定为零。四边 128 个输出点相对作者模型的原图取样位置 RMS 差从 389.99 降至 23.22 px，训练 RMS 从 0.682 变为 0.692 px。这项边界测试衡量两个映射的一致性；边缘处的真实标定精度仍需补拍检查。

## 导入自有数据

「导入图像与位姿」将自有照片、同一时刻的机器人位姿及本次选择的板规格组成新数据集。板规格由导入窗口传给求解器，位姿 CSV 只保存位姿。可选「自定义尺寸」填写，也可从 Koide、METRIC、Cal2 预设开始修改。Koide 每排 4 点、11 排交错，共 44 点，相邻排半间距错位会占据 8 个横向位置。一键加载的内置样例使用与其真实靶板一致的规格。[使用新下载的 Cal2 实拍数据练习](../data/import-examples/Cal2/README.md)

1. 准备同一分辨率的标定图像。每张图用独立的帧 ID 命名，如 `0001.png`。CSV 中的 `id` 与图像文件名去掉扩展名后相同，前导零也须一致。选择 [矩阵模板](../templates/poses-matrix.csv) 或 [六参数模板](../templates/poses-six.csv)。
2. 眼在手上时将相机固定在机器人末端，靶标固定在基座工作区。眼在手外时相机固定在工作区，靶标固定到末端。每次机器人静止后记录对应的实际末端位姿和图像。改变倾角和转轴方向，覆盖多种距离、视角和画面位置。
3. 矩阵 CSV 按行优先提供 16 个元素。六参数 CSV 的前三列为 XYZ，后三列按 X、Y、Z 命名。欧拉角选定顺序后，对应旋转角仍从其轴名列读取。外旋按固定轴顺序左乘，内旋按移动轴顺序右乘。旋转向量的方向是转轴，长度是转角。导入时选择角度和长度单位以及变换方向。
4. 棋盘填写内角点数，行列须一奇一偶。黑白对比用于统一 180° 朝向。非对称圆点板上的「每排」按 OpenCV 有序点列计数，照片旋转不改变规格。间距填同排相邻圆心之间的距离，相邻排沿该方向错开半个间距。可提供 [内参模板](../templates/camera.json) 中所示的针孔参数，或让程序用标定组估计内参。畸变顺序为 `k1,k2,p1,p2,k3,k4,k5,k6`，可填 0、4、5 或 8 项。填写实际图像尺寸及标定焦距。
5. 一键标定后查看留出误差、三维坐标轴及矩阵。导出三件文件。JSON 保存变换、内参、标定板坐标、分组和实际参与求解的帧号。CSV 保存逐帧状态、误差和统一后的机器人位姿。HTML 可直接打开。

## 数学约定与验证

`T_A_B` 作用于列向量，将 B 中的坐标变换到 A。应用内部以毫米存储平移。机器人姿态 G 为 `T_base_end_effector`，PnP 的 C 为 `T_camera_target`。眼在手上将 G、C 输入 Park，解得 X 为 `T_end_effector_camera`，标定板固定关系为 GXC。眼在手外将 G 的逆与 C 输入 Park，解得 X 为 `T_base_camera`，标定板固定关系为 G⁻¹XC。安装关系用标定组各帧的平移与对齐符号的单位四元数求平均。

先按机器人位姿分组。同一组的近邻阈值是 0.5 mm、0.15°，采用传递连通分组。从排序后的第三组起每五组取一组留出。整个数据集至少需要 6 组不同姿态，手眼拟合至少需要 5 张有效标定帧及足够的多轴转动，验证还需至少一张有效留出图。留出帧的机器人位姿预测板的位置与像素。该帧的 PnP 只作为比对观测。平移差为两板原点的距离，旋转差为相对旋转夹角，像素差为各点二维欧氏距离的 RMS。图表按帧展示像素误差。

SPIRIT 的四视图用作者的去畸变人工标注做线性三角化并拟合平面。METRIC 参考旋转在 0.001 容差校验后归一化为单位四元数，参考平移使用作者原值。现场绝对定位精度需在实际作业空间测量独立靶点。

本次实拍验收中，METRIC 帧 `0113` 的背景误检被完整棋盘的黑白格校验排除。帧 `0143` 通过图像检测，但预测板姿态与单帧 PnP 相差 152.14°，该值保留在误差统计中。可从报告查到帧号，再在界面中查看照片和检测、预测叠点。运行 `python tools/verify_reports.py` 可从 CSV 复算两组 JSON 的 RMS、最大值、留出分组与帧数。

随附 `reports/` 保留此前 Release 验收基线。本次工具集更新后的 Release 教学验收和逐帧导出位于 `build/accuracy-verify/Release`，Debug 一键验收输出目录为 `build/toolset-verify/Debug`。METRIC Debug 全序列耗时长于 Release，日常使用可打开 `release` 中的应用。

## 构建、运行与调试

1. 本工程在 Visual Studio Community 2026、MSVC v145、.NET 10 SDK 和 Windows SDK 上验证。安装「使用 C++ 的桌面开发」与 .NET 桌面开发组件。原工程把工具集固定在 VS 2022 的 `v143`，本机只有 `v145`，因此在编译任何 C++ 源文件前即报 `MSB8020`。现在 `HandEyeNative.vcxproj` 显式引用 `$(DefaultPlatformToolset)`，本机求值为 `v145`。C++ 源码使用 C++17。OpenCV 包内的 `vc16` 是供应方的目录名，可保留原有路径。[MSVC 二进制兼容条件](https://learn.microsoft.com/en-us/cpp/porting/binary-compat-2015-2017)
2. 将 [OpenCV 4.12.0 Windows 官方包](https://github.com/opencv/opencv/releases/tag/4.12.0) 解压到 `third_party`，使头文件位于 `third_party/opencv/build/include`，库位于 `third_party/opencv/build/x64/vc16/lib`。
3. 打开 `HandEyes.slnx`，选择 x64 Debug 或 Release，生成解决方案。在解决方案上选择相应的 WPF 启动项目。命令行可从 Visual Studio 开发者终端执行：

   ```powershell
   MSBuild HandEyes.slnx /restore /m:1 /p:Configuration=Release /p:Platform=x64
   MSBuild HandEyes.slnx /m:1 /p:Configuration=Debug /p:Platform=x64
   .\tools\stage-release.ps1
   ```

4. 在项目根目录执行下列示例可通过正常窗口路径运行实拍验收。成功时输出目录含 `verified.txt`、报告和快照；失败时查看 `failure.txt`。教学验收还检查放大黑白边界的实际像素、不同 DPI 的选点、直接投影与叠图的一致性，以及两种精度对照。将参数改成 `--verify-sample` 可单独运行一键标定流程。

   ```powershell
   .\release\EyeInHand.exe --verify-learning build\manual-check\EyeInHand
   .\release\EyeToHand.exe --verify-learning build\manual-check\EyeToHand
   ```

5. 调试时把所需的 WPF 应用设为启动项目，选择 x64 Debug，在 C# 项目调试配置中启用本机代码调试。可在 `Calibration.Observe` 和 `he_pnp_details` 两处设置断点。通过 VS「调试 → 窗口 → 模块」查看实际加载的 `HandEyeNative.dll` 路径和符号。Debug 应用目录应含同次构建的 `HandEyeNative.pdb` 和 `opencv_world4120d.dll`；Release 随附 `opencv_world4120.dll`。

| 首个报错或现象 | 核对位置 |
| --- | --- |
| MSB8020 找不到工具集 | 在 VS 2026 开发者终端运行 `MSBuild native/HandEyeNative.vcxproj /p:Platform=x64 /getProperty:PlatformToolset`。本机返回 v145。检查 C++ 工作负载和命令行的工具集覆盖参数。 |
| 找不到 Microsoft.Cpp.Default.props | 使用 VS 开发者终端里的完整 MSBuild 生成混合解决方案。工程通过 C++ targets 寻找编译器。 |
| C1083 或 LNK1104 涉及 OpenCV | 分别核对 `third_party/opencv/build/include/opencv2` 和 `x64/vc16/lib` 中对应配置的导入库。 |
| 启动后 DllNotFoundException / EntryPointNotFoundException | 核对应用目录内 x64 原生 DLL、同配置 OpenCV DLL 和 VC 运行库。重新生成整个解决方案再运行打包脚本，确保新增的精度对照入口已随 DLL 部署。 |

| 查找目标 | 实现 |
| --- | --- |
| 应用入口与按钮 | `app/Common/Program.cs`、`MainWindow.xaml.cs` |
| 教学、图像交互和正运动学 | `app/Common/MainWindow.Lessons.cs`、`PhotoViewport.cs`、`LessonGeometry.cs` |
| 图片与位姿配对、格式转换 | `app/Common/Dataset.cs` |
| 留出分组、求解编排和验证 | `app/Common/Calibration.cs` |
| 分步操作与精度对照 | `app/Common/MainWindow.Methods.cs`、`AccuracyComparison.Calculate` |
| 橙圈的两种计算路径 | `Calibration.Verify` 批量投影，`RobotProjectionChain.Follow` 和 `ProjectionSteps.FromCamera` 展开同一计算 |
| P/Invoke、图像检测、PnP、Park、平面重建 | `app/Common/Native.cs` → `native/calibration.cpp` |
| 中文报告和结构化输出 | `app/Common/Report.cs` |

WPF 界面将相机图像解码到 Gray8；后台任务按帧调用 C ABI。双精度矩阵均为连续的行优先缓冲区，缓冲区由托管侧分配和释放，原生调用完成后不持有指针。原生入口用整数返回状态，异常在 DLL 内处理。

