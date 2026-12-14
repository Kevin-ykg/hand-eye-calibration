using System.Windows;
using System.Windows.Controls;

namespace HandEyes;

public partial class MainWindow
{
    private void RefreshMethodGuide()
    {
        MethodPanel.Children.Clear();
        bool onHand = setup == Setup.EyeInHand;
        switch (Current)
        {
            case Lesson.Intrinsics:
                Method("1　拍什么样的图", "固定镜头焦距、对焦、分辨率和裁剪。整块刚性平板及其边缘要清晰可见。让板出现在中心、四边和四角，绕不同轴倾斜并改变距离。运动模糊、反光和反复拍同一正视角会削弱约束。");
                Method("2　对应板点与图像像素",
                    data?.Board.Charuco != null
                        ? "ChArUco 样例先在原图找棋盘内角点，用解码标记匹配物理点号。标记覆盖一部分板面时，仍可用它确定完整棋盘的点序。"
                        : data?.Board.Circles == true
                        ? "按板面交错顺序生成 Z=0 的毫米坐标。findCirclesGrid 用 ASYMMETRIC_GRID 返回有序圆心。检查板方向、点号和实际中心距。"
                        : "棋盘填写内角点列数和行数。仅相机模式优先在原图搜索棋盘，手眼模式先尝试半分辨率。两种模式均在原图用 cornerSubPix 精化角点，再按黑白格固定点序。");
                Method("3　张正友平面标定", "每幅图的板点与像素确定一个平面单应。calibrateCamera 用多个单应初始化内参，再用 Levenberg–Marquardt 联合调整 K、D 和各帧板位姿。估计使用标定组有效图，至少需要 3 张。");
                Method("4　读出结果", "K 含 fx、fy、cx、cy（px）。可选 0～3 个径向项和 0 或 2 个切向项，其余系数固定为零。程序估计各帧板位姿，并给出总体和逐帧的重投影 RMS。");
                Method("5　判断是否可信", data?.ImagesOnly == true
                    ? "比较下方板点覆盖与留出照片中的直线。放大原图与校正图的相同位置，沿棋盘格观察。重新估计内参前会先检查图像质量。"
                    : "比较逐帧 RMS 和下方采样覆盖，再检查画面边缘的去畸变图。第一步可以重算内参，第五步可用相同留出帧比较模型。");
                break;
            case Lesson.Pnp:
                Method("1　固定成像模型", "给定正式 K、D、有序板点（mm）和该帧原图检测点（px）。棋盘行列、圆点交错方向或毫米间距错误都会传递到平移。");
                Method("2　求板到相机的位姿", "solvePnP 使用 SOLVEPNP_ITERATIVE，以平面单应分解初始化并迭代最小化重投影误差。Rodrigues 把旋转向量（rad）转为 R，tvec 给出板原点的相机坐标（mm）。检查每个点的相机深度为正。");
                Method("3　看点也看姿态", "已得到相机坐标时，可直接调用 projectPoints(P相机, 0, 0, K, D) 得到蓝十字的原图坐标。蓝十字与绿点的距离反映本帧拟合。小棋盘或近正视图可能有两个投影相近的平面位姿，需结合其他姿态和机器人链检查。");
                break;
            case Lesson.Robot:
                Method("1　按 ID 配对", "每张照片匹配曝光时刻的实际机器人末端位姿。核对前导零、TCP、基座、长度及角度单位。静止采集可减少图像与位姿的时间差。");
                Method("2　统一坐标方向", "真实计算读取 G = T_基座_末端，作用于列向量，平移为 mm。导入逆方向矩阵时取逆；欧拉角须给出轴顺序和内外旋。样例直接提供矩阵。");
                Method("3　确定工具坐标", "控制器可以记录法兰，也可以记录当前 TCP。导入时按控制器的实际输出选择。已知工具安装矩阵 T_法兰_TCP 时，TCP 位姿右乘它的逆即可还原法兰位姿。偏置留空时，手眼结果直接以记录的末端为准。");
                Method("4　对照正运动学", "用关节角时，依次相乘得到法兰位姿，再右乘 T_法兰_TCP 得到工具位姿。UR5 滑块用于演示。实拍求解使用左侧选中帧的机器人记录和导入时指定的工具。");
                break;
            case Lesson.HandEye:
                Method("1　配对两条运动链", onHand
                    ? "相机刚性固定到末端，标定板固定到工作区。每帧取 Qᵢ = Gᵢ 和 PnP 的 Cᵢ = T_相机_板。"
                    : "相机固定在基座侧，标定板刚性固定到末端。每帧先取 Qᵢ = Gᵢ⁻¹，再配对 PnP 的 Cᵢ = T_相机_板。");
                Method("2　从帧对消去固定板位姿", "令 Y = Qᵢ X Cᵢ。两帧共享 Y，因此 A = Qⱼ⁻¹ Qᵢ，B = Cⱼ Cᵢ⁻¹，得到 AX = XB。在「操作与结果」中任选两张标定帧可检查这一等式。");
                Method("3　用全部有效标定帧求解", "至少 5 张有效标定帧。SVD 检查相对旋转向量有两个独立方向，再由 calibrateHandEye 的 PARK 方法先估计旋转，再估计平移。只平移或只绕一轴时，部分自由度无法可靠确定。");
                Method("4　冻结安装关系", onHand
                    ? "X = T_末端_相机，Y = T_基座_板。对各帧 Gᵢ X Cᵢ 的平移和同号单位四元数求平均，形成 Y。"
                    : "X = T_基座_相机，Y = T_末端_板。对各帧 Gᵢ⁻¹ X Cᵢ 的平移和同号单位四元数求平均，形成 Y。");
                Method("5　交给留出帧检验", "刚体矩阵应满足 RᵀR ≈ I、det(R) ≈ +1。继续用冻结的 X、Y 和新姿态预测板点，在第五步检查 px、mm 和 °。");
                break;
            case Lesson.Validation:
                Method("1　独立预测橙圈", "用本帧机器人位姿和冻结的 X、Y 将板点送到相机。到达 P相机 后直接用 projectPoints(P相机, 0, 0, K, D) 投到原图。展开「橙圈怎样算出来」可看所选点的数值。");
                Method("2　分别读三个误差", "px 比较预测和检测的同号点；mm 比较预测与 PnP 的板原点；° 比较两者的旋转。训练集和留出集按机器人姿态分组。现场绝对精度还需要独立量具或参考点。");
                Method("3　在当前数据上比较内参", "固定检测点、分组及 Park 方法。试验仅用标定组重估 K、D（固定 k3=0），重算每帧 PnP、X、Y，再与正式方案在共同有效的留出帧上比较。");
                ComparisonControls(AccuracyTrial.FixedK3, "固定 k3");
                Method("4　单独比较手眼求解器", "保持正式 K、D、机器人位姿、PnP 和标定组相同，比较 Park、Horaud、Tsai、Andreff 和 Daniilidis。所有方法用相同规则计算板安装关系。");
                ComparisonControls(AccuracyTrial.Horaud, "Horaud");
                ComparisonControls(AccuracyTrial.Tsai,"Tsai");
                ComparisonControls(AccuracyTrial.Andreff,"Andreff");
                ComparisonControls(AccuracyTrial.Daniilidis,"Daniilidis");
                Method("5　鲁棒联合试算","以 Park 为初值，固定内参，仅使用训练帧对两个刚体进行联合优化。Huber 转折为 2 px，最多迭代 20 轮。");
                ComparisonControls(AccuracyTrial.Robust,"鲁棒联合");
                if(result!=null) StabilityControls(result);
                Method("6　检查影响最大的帧", "放大原图检查角点顺序、反光、运动模糊和配对。对平面小靶可试 IPPE 双解并比较几何一致性；若精化 X、Y，可在标定组联合最小化带鲁棒损失的像素残差。保留全部有效留出帧作评估。");
                if (result != null)
                    ButtonIn(MethodPanel, "查看旋转差最大的留出帧", (_, _) =>
                    {
                        SelectFrame(result.Holdout.MaxBy(o => o.Degrees));
                        reveal = true;
                        DetectedLayer.IsChecked = true;
                        InspectorTabs.SelectedIndex = 0;
                        RefreshLesson();
                    });
                break;
        }
    }

    private void Method(string title, string description)
    {
        var key = (Current,title);
        var body = new StackPanel { Margin = new Thickness(14,3,4,5) };
        Body(body,description);
        var row = new Expander { Header = title, Content = body, Margin = new Thickness(0,8,0,2),
            IsExpanded = methodExpanded.GetValueOrDefault(key,title.StartsWith("1")) };
        row.Expanded += (_,_) => methodExpanded[key] = true;
        row.Collapsed += (_,_) => methodExpanded[key] = false;
        MethodPanel.Children.Add(new Border { Child = row, Padding = new Thickness(8,3,8,5),
            Background = MethodPanel.Children.Count % 2 == 0 ? BandTeal : BandBlue, CornerRadius = new CornerRadius(5),
            Margin = new Thickness(0,3,0,5) });
    }

    private readonly Dictionary<(Lesson,string),bool> methodExpanded = new();

    private void ComparisonControls(AccuracyTrial experiment, string name)
    {
        if (result == null) { Body(MethodPanel, "完成「计算预测」后可运行对照。"); return; }
        if (accuracyResults.TryGetValue(experiment, out var scores)) { ShowAccuracyScores(name, scores); return; }
        if (experiment == AccuracyTrial.FixedK3 && detections?.Quality.Passed == false)
            Body(MethodPanel, "采集质量有待改进。可运行对照，并结合共同留出帧判断结果。");
        ButtonIn(MethodPanel, $"运行{name}对照", async (_, _) =>
        {
            try { await Work(_ => CompareAccuracy(experiment)); }
            catch (Exception error) { ShowError(error); }
        });
    }

    private async Task CompareAccuracy(AccuracyTrial experiment)
    {
        if (accuracyResults.ContainsKey(experiment) || result == null || detections == null) return;
        var (baseline, detected) = (result, detections);
        Status.Text = "正在用标定组计算对照方案并预测留出帧…";
        var token = operation?.Token ?? default;
        var comparison = await Task.Run(() => AccuracyComparison.Calculate(baseline,detected,experiment,token),token);
        token.ThrowIfCancellationRequested();
        accuracyResults[experiment] = comparison;
        Status.Text = "对照完成，可在「方法与精度」查看共同留出帧的误差";
    }

    private void ShowAccuracyScores(string name, AccuracyComparison c)
    {
        var a = c.Baseline;
        var b = c.Candidate;
        string formal = data?.Camera == null ? (cameraReview?.Reduced == true ? "仅 k1 估计" : RequestedFit?.Label ?? "五参数估计") : "已加载内参";
        Body(MethodPanel, $"正式（{formal} · Park） → {name}\n" +
            $"手眼标定帧 {c.BaselineTraining} / {c.TrialTraining}，有效留出帧 {c.BaselineValid} / {c.TrialValid}。以下 RMS 使用共同的 {c.Shared} 帧。");
        Body(MethodPanel, $"单帧 PnP　{a.PnpPx:F3} → {b.PnpPx:F3} px\n机器人链　{a.ChainPx:F2} → {b.ChainPx:F2} px\n" +
            $"板原点差　{a.TranslationMm:F2} → {b.TranslationMm:F2} mm\n板姿态差　{a.RotationDeg:F2} → {b.RotationDeg:F2}°", Tea);
        if (c.CameraTrainingRms is {} trainRms)
            Body(MethodPanel, $"固定 k3 的训练重投影 RMS 为 {trainRms:F3} px。单帧 PnP 允许每幅留出图重新拟合位姿；机器人链只用机器人记录预测。");
        Body(MethodPanel, "导出使用正式方案。");
        if (result?.Reference is {} original && c.TrialReference is {} trial)
            Body(MethodPanel, $"与作者参考外参的差值　{original.Mm:F2} → {trial.Mm:F2} mm，{original.Deg:F2} → {trial.Deg:F2}°。");
    }
}
