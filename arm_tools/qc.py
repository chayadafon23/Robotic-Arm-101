"""ตรวจคุณภาพ dataset ก่อนส่ง B (อ่านไฟล์อย่างเดียว ไม่ต่อแขน ไม่เปิดกล้อง)

ตรวจ:
  - ตัวเลข: จำนวน episode, เฟรมต่อ ep (สั้นผิดปกติ?), Hz จากไฟล์ notes
  - ภาพ: เฟรมดำ, เฟรมค้าง (ภาพเหมือนเดิมติดกันนาน = กล้องหลุด/ค้าง)
  - มุมข้อต่อ: ep ที่แขนแทบไม่ขยับ, gripper ไม่เปิด-ปิด, มุมกระโดดผิดปกติ
  - contact sheet: 1 แถว/ep = gripper ต้น/กลาง/ท้าย | top ต้น/กลาง/ท้าย → arm_tools\\out\\qc_<name>_pN.png

รันจาก A:\\Project\\Robotic-Arm-101:
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\qc.py --name test_record
"""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import av
import cv2
import numpy as np
import pandas as pd

DATASETS_DIR = Path(__file__).resolve().parent.parent / "datasets"
OUT_DIR = Path(__file__).resolve().parent / "out"

# ---------- เกณฑ์ (ปรับได้) ----------
EXPECTED_SECONDS = 15
MIN_LENGTH_RATIO = 0.9  # ep สั้นกว่า 90% ของ 15 วิ = ผิดปกติ
LOW_HZ = 27.0
DARK_MEAN = 15  # ความสว่างเฉลี่ย (0-255) ต่ำกว่านี้ = เฟรมดำ
FROZEN_DIFF = 0.3  # ต่างจากเฟรมก่อนน้อยกว่านี้ (ภาพย่อ, 0-255) = ภาพเหมือนเดิม
FROZEN_RUN = 15  # เหมือนเดิมติดกัน ≥ 15 เฟรม (0.5 วิ) = สงสัยค้าง
MAX_DUP_RATIO = 0.25  # เฟรมซ้ำกับเฟรมก่อนเกิน 25% ของ ep = กล้องให้ภาพใหม่ช้ากว่า 30 fps มาก
MIN_ARM_MOTION = 20.0  # ผลรวมช่วงที่ 5 ข้อแรกขยับ (องศา) น้อยกว่านี้ = แขนแทบไม่ขยับ
MIN_GRIPPER_MOTION = 10.0  # gripper เปิด-ปิดน้อยกว่านี้ (0-100) = ไม่ได้คีบ
MAX_JUMP = 15.0  # มุมเปลี่ยนเกินนี้ใน 1 เฟรม = กระโดดผิดปกติ
THUMB = (160, 120)
EPS_PER_PAGE = 20


def load(root: Path):
    info = json.loads((root / "meta" / "info.json").read_text(encoding="utf-8"))
    episodes = pd.concat(pd.read_parquet(f) for f in sorted((root / "meta" / "episodes").rglob("*.parquet")))
    data = pd.concat(pd.read_parquet(f) for f in sorted((root / "data").rglob("*.parquet")))
    return info, episodes.sort_values("episode_index").reset_index(drop=True), data


def scan_camera(root: Path, info: dict, episodes: pd.DataFrame, key: str):
    """อ่านวิดีโอของกล้อง 1 ตัวทีละเฟรม: นับเฟรมดำ/ค้างต่อ ep และเก็บภาพต้น/กลาง/ท้าย"""
    fps = info["fps"]
    col = f"videos/{key}"
    stats = {ep: {"dark": 0, "frozen_run": 0, "decoded": 0, "dup": 0} for ep in episodes["episode_index"]}
    thumbs = defaultdict(dict)

    # ep ที่อยู่ในไฟล์วิดีโอเดียวกัน → ช่วงเฟรมในไฟล์นั้น
    by_file = defaultdict(list)
    for _, e in episodes.iterrows():
        f = (int(e[f"{col}/chunk_index"]), int(e[f"{col}/file_index"]))
        start = round(e[f"{col}/from_timestamp"] * fps)
        by_file[f].append((start, start + int(e["length"]), int(e["episode_index"]), int(e["length"])))

    for (chunk, file), spans in by_file.items():
        path = root / info["video_path"].format(video_key=key, chunk_index=chunk, file_index=file)
        container = av.open(str(path))
        prev, run = None, 0
        for i, frame in enumerate(container.decode(container.streams.video[0])):
            span = next((s for s in spans if s[0] <= i < s[1]), None)
            if span is None:
                continue
            start, _, ep, length = span
            local = i - start
            img = frame.to_ndarray(format="bgr24")
            small = cv2.cvtColor(cv2.resize(img, (80, 60)), cv2.COLOR_BGR2GRAY).astype(np.float32)
            st = stats[ep]
            st["decoded"] += 1
            if small.mean() < DARK_MEAN:
                st["dark"] += 1
            if local == 0:
                prev, run = None, 0
            same = prev is not None and np.abs(small - prev).mean() < FROZEN_DIFF
            st["dup"] += same  # เฟรมซ้ำกับเฟรมก่อน (กล้องส่งภาพใหม่ไม่ทันรอบอัด)
            run = run + 1 if same else 0
            st["frozen_run"] = max(st["frozen_run"], run + 1 if run else 0)
            prev = small
            if local in (0, length // 2, length - 1):
                thumbs[ep][local] = cv2.resize(img, THUMB)
        container.close()
    return stats, thumbs


def load_notes(name: str) -> dict[int, dict]:
    path = DATASETS_DIR / f"{name}_notes.csv"
    if not path.exists():
        return {}
    notes = pd.read_csv(path)
    return {int(r.episode_index): r._asdict() for r in notes.itertuples(index=False)}


def contact_sheets(name, episodes, cams, thumbs) -> list[Path]:
    OUT_DIR.mkdir(exist_ok=True)
    blank = np.zeros((THUMB[1], THUMB[0], 3), np.uint8)
    rows = []
    for _, e in episodes.iterrows():
        ep, length = int(e["episode_index"]), int(e["length"])
        tiles = [thumbs[c][ep].get(i, blank) for c in cams for i in (0, length // 2, length - 1)]
        row = np.hstack(tiles)
        cv2.putText(row, f"ep {ep}", (5, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(row, f"ep {ep}", (5, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA)
        rows.append(row)

    header = np.full((30, THUMB[0] * 3 * len(cams), 3), 40, np.uint8)
    for k, c in enumerate(cams):
        label = f"{c.split('.')[-1]}: start | middle | end"
        cv2.putText(header, label, (k * THUMB[0] * 3 + 8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 1, cv2.LINE_AA)

    paths = []
    for p in range(0, len(rows), EPS_PER_PAGE):
        path = OUT_DIR / f"qc_{name}_p{p // EPS_PER_PAGE + 1}.png"
        cv2.imwrite(str(path), np.vstack([header, *rows[p:p + EPS_PER_PAGE]]))
        paths.append(path)
    return paths


def main() -> None:
    p = argparse.ArgumentParser(description="QC dataset (อ่านไฟล์อย่างเดียว)")
    p.add_argument("--name", required=True, help="ชื่อ dataset ใน datasets\\")
    args = p.parse_args()

    root = DATASETS_DIR / args.name
    if not (root / "meta" / "info.json").exists():
        raise SystemExit(f"❌ ไม่พบ dataset ที่ {root}")
    info, episodes, data = load(root)
    fps = info["fps"]
    cams = [k for k, ft in info["features"].items() if ft["dtype"] == "video"]
    joint_names = [n.removesuffix(".pos") for n in info["features"]["observation.state"]["names"]]
    notes = load_notes(args.name)
    min_len = int(EXPECTED_SECONDS * fps * MIN_LENGTH_RATIO)

    print(f"dataset {args.name}: {len(episodes)} ep, {len(data)} เฟรม, {fps} fps, กล้อง {cams}")
    print("กำลังอ่านวิดีโอ...")
    cam_stats, thumbs = {}, {}
    for c in cams:
        cam_stats[c], thumbs[c] = scan_camera(root, info, episodes, c)

    problems_total = 0
    target_counts: dict[str, int] = {}
    dup_head = "ซ้ำ% " + "/".join(c.split(".")[-1][0] for c in cams)  # เช่น ซ้ำ% g/t
    print(f"\n{'ep':>4}{'เฟรม':>7}{'Hz':>7}  {'ฉาก':<6}{'แขนขยับ°':>9}{'gripper':>9}{dup_head:>11}  ปัญหา")
    for _, e in episodes.iterrows():
        ep, length = int(e["episode_index"]), int(e["length"])
        state = np.stack(data.loc[data["episode_index"] == ep, "observation.state"].to_numpy())
        ranges = state.max(axis=0) - state.min(axis=0)
        arm_motion = float(ranges[:5].sum())
        grip_motion = float(ranges[joint_names.index("gripper")])
        jump = float(np.abs(np.diff(state, axis=0)).max()) if len(state) > 1 else 0.0
        note = notes.get(ep, {})
        hz = note.get("hz")

        issues = []
        if length < min_len:
            issues.append(f"สั้น ({length} < {min_len})")
        if hz is not None and float(hz) < LOW_HZ:
            issues.append(f"Hz ต่ำ")
        if arm_motion < MIN_ARM_MOTION:
            issues.append("แขนแทบไม่ขยับ")
        if grip_motion < MIN_GRIPPER_MOTION:
            issues.append("gripper ไม่เปิด-ปิด")
        if jump > MAX_JUMP:
            issues.append(f"มุมกระโดด {jump:.0f}°")
        for c in cams:
            st, short = cam_stats[c][ep], c.split(".")[-1]
            if st["decoded"] != length:
                issues.append(f"{short}: วิดีโอ {st['decoded']} เฟรม ≠ {length}")
            if st["dark"]:
                issues.append(f"{short}: ดำ {st['dark']} เฟรม")
            if st["frozen_run"] >= FROZEN_RUN:
                issues.append(f"{short}: ค้าง {st['frozen_run']} เฟรมติด")
            if st["dup"] > MAX_DUP_RATIO * length:
                issues.append(f"{short}: เฟรมซ้ำ {100 * st['dup'] / length:.0f}%")
        dup_text = "/".join(f"{100 * cam_stats[c][ep]['dup'] / length:.0f}" for c in cams)
        problems_total += bool(issues)

        hz_text = f"{float(hz):.1f}" if hz is not None else "-"
        scene = str(note.get("scene", "")) if note else "-"
        target = note.get("target") if note else None
        if isinstance(target, str):  # โหมดหลายสี: ต่อสีเป้าท้ายฉาก
            scene = f"{scene}/{target}"
            target_counts[target] = target_counts.get(target, 0) + 1
        status = "✅" if not issues else "⚠️ " + ", ".join(issues)
        print(f"{ep:>4}{length:>7}{hz_text:>7}  {scene:<6}{arm_motion:>9.0f}{grip_motion:>9.0f}"
              f"{dup_text:>11}  {status}")

    sheets = contact_sheets(args.name, episodes, cams, thumbs)
    print(f"\nสรุป: {len(episodes) - problems_total}/{len(episodes)} ep ไม่มีปัญหา")
    if target_counts:
        print("สีเป้า: " + "  ".join(f"{c} {n} ep" for c, n in sorted(target_counts.items())))
    print("contact sheet (เปิดดูเอง: กล้องไม่สลับ, สีไม่เพี้ยน, ท้าย ep ลูกบาศก์อยู่ในกล่อง):")
    for s in sheets:
        print(f"  {s}")


if __name__ == "__main__":
    main()
