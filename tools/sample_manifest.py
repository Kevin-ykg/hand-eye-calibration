"""核对随附实拍图、机器人位姿和独立标注，并生成可复用的 CSV 清单。"""
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "data"


def write_manifest(folder, groups, expected):
    rows = []
    for label, images, poses, suffix, marks in groups:
        photo_files = sorted(images.glob(f"*{suffix}.jpg" if suffix else "*.png"))
        ids = {p.stem.removesuffix(suffix) for p in photo_files}
        pose_files = {p.stem.removesuffix("_pose"): p for p in poses.glob("*_pose.csv" if suffix else "*.csv")}
        if ids != pose_files.keys():
            raise ValueError(f"{label}: 图像、位姿帧号不一致")
        for photo in photo_files:
            label_id = photo.stem.removesuffix(suffix)
            annotation = images / f"{label_id}_points.csv" if marks else None
            if marks and not annotation.exists():
                raise ValueError(f"{label}: 缺少人工标注 {label_id}")
            rows.append([label_id, label, photo.relative_to(folder),
                         pose_files[label_id].relative_to(folder),
                         annotation.relative_to(folder) if annotation else "",
                         "T_base_end_effector", "m"])
    if len(rows) != expected:
        raise ValueError(f"{folder}: 读到 {len(rows)} 组，预期 {expected} 组")
    with (folder / "pairs.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["id", "sequence", "image", "robot_pose", "undistorted_marks", "pose_direction", "translation_unit"])
        writer.writerows(rows)
    print(f"{folder.name}: {len(rows)} pairs")


def main():
    koide = ROOT / "koide"
    calib = koide / "st_handeye_eval" / "calib_test"
    spirit = koide / "st_handeye_eval" / "spirit_reconst"
    write_manifest(koide, [("calib_test", calib, calib, "_image", False),
                          ("spirit_reconst", spirit, spirit, "_image", True)], 22)
    metric = ROOT / "metric"
    camera = metric / "camera1"
    write_manifest(metric, [("camera1", camera / "image", camera / "pose", "", False)], 251)


if __name__ == "__main__":
    main()

