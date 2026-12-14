"""复核两个默认样例的正式导出、独立试算、停用训练帧和工位点检。"""
import argparse
import csv
import json
import math
from pathlib import Path


def check(value, message):
    if not value:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def verify(folder, workflow, baseline, mode):
    root, ui = folder / mode, workflow / mode
    for path in (root, ui):
        check((path / "verified.txt").exists() and not (path / "failure.txt").exists(), path)
    official = read(root / "extrinsic.json")
    check(official["Mode"] == mode and official["Algorithm"].endswith("/ Park"), mode)
    ids = set(official["SolverIds"])
    held = set(official["ValidationIds"])
    counts = (24, 6) if mode == "EyeInHand" else (13, 3)
    check((len(ids), len(held)) == counts and not ids & held, "分组数量或隔离错误")
    if baseline:
        reference = read(baseline / mode / "extrinsic.json")
        for key in ("Mode", "Transform", "Matrix", "Mount", "Camera", "Validation", "SolverIds", "ValidationIds"):
            check(reference[key] == official[key], f"{mode} {key} 与原版不一致")
    with (root / "frames.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    check(len(rows) == sum(counts) and {row["id"] for row in rows} == ids | held, "帧表不完整")
    selected = [row for row in rows if row["group"] == "验证"]
    check({row["id"] for row in selected} == held, "验证帧表不一致")
    for name, key in (("Pixel", "pixel_rms"), ("Translation", "translation_mm"), ("Rotation", "rotation_deg")):
        values = [float(row[key]) for row in selected]
        score = official["Validation"][name]
        rms = math.sqrt(sum(v * v for v in values) / len(values))
        check(abs(rms - score["Rms"]) <= 0.000051, key)
        check(selected[values.index(max(values))]["id"] == score["WorstFrame"], name)
    excluded = read(ui / "excluded" / "extrinsic.json")
    removed = set(excluded["ExcludedIds"])
    check(len(removed) == 1 and removed <= ids and set(excluded["SolverIds"]) == ids - removed and
          set(excluded["ValidationIds"]) == held, "停用训练帧影响留出组或仍参与手眼求解")
    tests = read(root / "experiments.json")
    names = {"FixedK3", "Horaud", "Tsai", "Andreff", "Daniilidis", "Robust"}
    check(tests["Official"] == "Park" and set(tests["Trials"]) == names, "试算项目缺失")
    for name, trial in tests["Trials"].items():
        check(trial["Shared"] == len(held) and trial["TrialTraining"] == len(ids), name)
        check(all(math.isfinite(x) and x >= 0 for x in trial["Candidate"].values()), name)
        check(trial["Baseline"]["ChainPx"] == official["Validation"]["Pixel"]["Rms"], name)
    stability = tests["Stability"]
    check(len(stability["Rows"]) + stability["Failed"] == len(ids) + 24, "重采样数量错误")
    check({x["Omitted"] for x in stability["Rows"] if x["Omitted"]} == ids, "缺少留一结果")
    grasp = read(root / "grasp-spatial.json")
    field = read(root / "field-acceptance.json")
    check(grasp["Status"] == "OfflineCandidate" and field["Status"] == "待现场验收" and
          grasp["CalibrationVersion"] == field["CalibrationVersion"], "工位状态错误")
    print(f"{mode} 通过，正式训练 {len(ids)} 帧，留出 {len(held)} 帧，试算 {len(names)} 组")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workcell", type=Path, help="--verify-workcell 输出的父目录")
    parser.add_argument("workspace", type=Path, help="--verify-v3 输出的父目录")
    parser.add_argument("--baseline", type=Path, help="原版结果父目录，可选。同一主机和 OpenCV 构建下精确比较")
    args = parser.parse_args()
    for name in ("EyeInHand", "EyeToHand"):
        verify(args.workcell, args.workspace, args.baseline, name)
