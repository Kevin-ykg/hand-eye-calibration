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
                Method("2　建立毫米与像素的对应",
                    data?.Board.Circles == true
                        ? "按板面交错顺序生成 Z=0 的毫米坐标。findCirclesGrid 用 ASYMMETRIC_GRID 返回有序圆心。检查板方向、点号和实际中心距。"
                        : "棋盘填写内角点列数和行数。findChessboardCorners 先搜半分辨率，再回原图由 cornerSubPix 精化。黑白格核验固定点序。非对称圆点板走 findCirclesGrid 分支。");
                Method("3　张正友平面标定", "每幅图的板点与像素确定一个平面单应。calibrateCamera 用多个单应初始化内参，再用 Levenberg–Marquardt 联合调整 K、D 和各帧板位姿，最小化原图上点的重投影平方误差。只用标定组，至少 5 张有效图。");
                Method("4　读出结果", "K 含 fx、fy、cx、cy（px）。默认估计 k1、k2、p1、p2、k3，缓冲区尾部补零。求解还得到各帧 rvec、tvec、总体和逐帧 RMS。本页显示 K、D、RMS，第二步用正式 K、D 重求各帧外参。");
                Method("5　判断是否可信", "比较逐帧 RMS 和下方采样覆盖，再检查画面边缘的去畸变图。样例的一键标定使用作者参数；点击「用标定组重算」可并排查看试算值。第五步可用相同留出帧比较模型。");
                break;
            case Lesson.Pnp:
                Method("1　固定成像模型", "给定正式 K、D、有序板点（mm）和该帧原图检测点（px）。棋盘行列、圆点交错方向或毫米间距错误都会传递到平移。");
                Method("2　求板到相机的位姿", "solvePnP 使用 SOLVEPNP_ITERATIVE，以平面单应分解初始化并迭代最小化重投影误差。Rodrigues 把旋转向量（rad）转为 R，tvec 给出板原点的相机坐标（mm）。检查每个点的相机深度为正。");
                Method("3　看点也看姿态", "projectPoints 将板点投回原图。蓝十字与绿点的距离反映本帧拟合。小棋盘或近正视图可能有两个投影相近的平面位姿，需结合其他姿态和机器人链检查。");
                break;
            case Lesson.Robot:
                Method("1　按 ID 配对", "每张照片匹配曝光时刻的实际机器人末端位姿。核对前导零、TCP、基座、长度及角度单位。静止采集可减少图像与位姿的时间差。");
                Method("2　统一坐标方向", "真实计算读取 G = T_基座_末端，作用于列向量，平移为 mm。导入逆方向矩阵时取逆；欧拉角须给出轴顺序和内外旋。样例直接提供矩阵。");
                Method("3　对照正运动学", "用关节角时应将各节变换依次相乘，再乘法兰到工具的偏置。此页 UR5 滑块演示这个乘法顺序。求解手眼时使用左侧实拍帧配对的 G。");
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
                Method("4　单独比较手眼求解器", "保持正式 K、D、机器人位姿、PnP 和标定组相同，将 Park 换为 Horaud 四元数法。两者都调用 calibrateHandEye，板安装关系都用相同规则求平均。");
                ComparisonControls(AccuracyTrial.Horaud, "Horaud");
                Method("5　检查影响最大的帧", "放大原图检查角点顺序、反光、运动模糊和配对。对平面小靶可试 IPPE 双解并比较几何一致性；若精化 X、Y，可在标定组联合最小化带鲁棒损失的像素残差。保留全部有效留出帧作评估。");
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
        MethodPanel.Children.Add(new TextBlock { Text = title, FontWeight = FontWeights.SemiBold,
            TextWrapping = TextWrapping.Wrap, Foreground = Tea, Margin = new Thickness(0,10,0,2) });
        Body(MethodPanel, description);
    }

    private void ComparisonControls(AccuracyTrial experiment, string name)
    {
        if (result == null) { Body(MethodPanel, "完成「计算预测」后可运行对照。"); return; }
        if (accuracyResults.TryGetValue(experiment, out var scores)) { ShowAccuracyScores(name, scores); return; }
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
        accuracyResults[experiment] = await Task.Run(() => AccuracyComparison.Calculate(baseline, detected, experiment));
        Status.Text = "对照完成，可在「方法与精度」查看共同留出帧的误差";
    }

    private void ShowAccuracyScores(string name, AccuracyComparison c)
    {
        var a = c.Baseline;
        var b = c.Candidate;
        string formal = data?.Camera == null ? (cameraReview?.Reduced == true ? "仅 k1 估计" : "五参数估计") : "已加载内参";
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
