"""复核导出的坐标语义、留出分组与 CSV/JSON 统计一致性。"""
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "reports"


def verify(path, direction, expected_frames):
    report = json.loads((path / "extrinsic.json").read_text(encoding="utf-8"))
    with (path / "frames.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert report["Transform"] == direction and report["LengthUnit"] == "mm"
    assert len(rows) == expected_frames
    training, validation = set(report["TrainingIds"]), set(report["ValidationIds"])
    assert not training & validation
    assert training | validation == {row["id"] for row in rows}
    assert set(report["SolverIds"]) <= training
    for name, field in (("Pixel", "pixel_rms"), ("Translation", "translation_mm"), ("Rotation", "rotation_deg")):
        pairs = [(float(row[field]), row["id"]) for row in rows if row["id"] in validation and row[field]]
        summary = report["Validation"][name]
        maximum, _ = max(pairs)
        assert summary["Count"] == len(pairs)
        assert math.isclose(summary["Max"], maximum, abs_tol=0.000051)
        assert math.isclose(summary["Rms"], math.sqrt(sum(v*v for v, _ in pairs) / len(pairs)), abs_tol=0.000051)
        assert any(name == summary["WorstFrame"] and abs(v-maximum) < 0.000051 for v, name in pairs)
    assert report["Matrix"][12:] == [0, 0, 0, 1]
    if direction == "T_end_effector_camera":
        assert report["IndependentPlaneRmsMm"] is not None
    else:
        assert report["ReferenceTranslationMm"] is not None
        assert next(row for row in rows if row["id"] == "0113")["status"] != "完成"
    print(path.name, len(rows), "frames,", report["Validation"]["Pixel"]["Count"], "valid holdouts")


if __name__ == "__main__":
    verify(ROOT / "eye-in-hand", "T_end_effector_camera", 18)
    verify(ROOT / "eye-to-hand", "T_base_camera", 251)

