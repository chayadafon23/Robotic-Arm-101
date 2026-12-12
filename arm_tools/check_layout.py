"""ตรวจ dataset โหมด --shuffle-layout จากภาพกล้อง top (อ่านไฟล์อย่างเดียว ไม่ต่อแขน ไม่เปิดกล้อง)

ตรวจต่อ episode:
  1. ผัง: ตำแหน่งลูกบาศก์ 4 สีในเฟรมแรก ตรงกับคอลัมน์ layout ใน notes ไหม
  2. ผลงาน: ในเฟรมสุดท้าย ลูกสีเป้าไม่อยู่บนพื้นแล้ว (ลงกล่อง) และลูกอื่นยังอยู่ครบ 3 ลูก

วิธี: หาสีด้วย HSV → ก้อนใหญ่สุดของแต่ละสี = กล่อง, ก้อนเล็ก = ลูกบาศก์
      แบ่ง TL/TR/BL/BR รอบจุดกลาง (median) ของลูกบาศก์ 4 ลูก (ตรงกับ SLOTS ใน record.py)
ใช้กับฉาก v2 (กล่อง 4 สีอยู่ครึ่งบนของภาพ top, ฐานแขนอยู่ล่าง) ถ้าเปลี่ยนฉาก/แสงมาก ต้องปรับ HSV และ TABLE_BOTTOM

ผลมี 3 แบบ:
  ✅ ผ่านทั้งสองข้อ
  ❌ ผังไม่ตรง notes (เห็นลูกครบ 4 สีแต่คนละช่อง) → ต้องแก้ notes หรือดูภาพ
  ⚠️ ตรวจไม่ได้ (ลูกชิดกล่องสีเดียวกัน / แขนบัง / สีซีด) → เปิดภาพ out\\layout_<name>_pN.png ดูเอง
ผลจริงกับ v2 (2026-12-10): 280 ep ติด ⚠️ ราว 1 ใน 3 และเมื่อดูภาพแล้วถูกทั้งหมด
ยกเว้น ep 102 ที่ notes จดผังสลับ (แก้ notes แล้ว)

รันจาก A:\\Project\\Robotic-Arm-101:
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\check_layout.py --name so101_color_pick_v2
    ... --start 104          ตรวจเฉพาะ ep 104 ขึ้นไป (เช่น ตรวจเฉพาะรอบที่อัดเพิ่ม)
"""

import argparse
import csv
import sys

import cv2
import numpy as np
from lerobot.datasets import LeRobotDataset

from record import DATASETS_DIR, HF_USER, SLOTS, notes_path, text_to_layout

TOP_KEY = "observation.images.top"
OUT_DIR = DATASETS_DIR.parent / "arm_tools" / "out"

# ---------- เกณฑ์ (ปรับได้ถ้าเปลี่ยนฉาก/แสง) ----------
HSV = {  # OpenCV: H 0-180, S/V 0-255 · แดงอยู่สองฝั่งของวงสี
    "red": [((0, 110, 70), (8, 255, 255)), ((170, 110, 70), (180, 255, 255))],
    "yellow": [((18, 110, 90), (35, 255, 255))],
    "green": [((45, 90, 50), (85, 255, 255))],
    "blue": [((95, 120, 60), (125, 255, 255))],
}
TABLE_BOTTOM = 0.62  # ใช้แค่ส่วนบน 62% ของภาพ top (ตัดฐานแขน/ขอบโต๊ะไม้)
CUBE_AREA = (120, 3000)  # พื้นที่ (พิกเซล) ของก้อนที่นับเป็นลูกบาศก์ · ใหญ่กว่านี้ = กล่อง
EPS_PER_PAGE = 12


def color_mask(hsv, color: str):
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in HSV[color]:
        m |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # ลบจุดเล็กๆ


def find_cubes(img) -> dict[str, list[tuple[float, float, int]]]:
    """ภาพ BGR → {สี: [(x, y, พื้นที่) ของลูกบาศก์ที่อยู่นอกกล่อง]}"""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    cut = int(img.shape[0] * TABLE_BOTTOM)
    found = {}
    for color in HSV:
        m = color_mask(hsv, color)
        m[cut:] = 0
        n, _, stats, centers = cv2.connectedComponentsWithStats(m)
        parts = sorted(((stats[i, cv2.CC_STAT_AREA], i) for i in range(1, n)), reverse=True)
        # parts[0] = ก้อนใหญ่สุด = กล่องสีนี้ · ที่เหลือขนาดพอดีลูกบาศก์ = ลูกบาศก์บนพื้น
        found[color] = [(centers[i][0], centers[i][1], area) for area, i in parts[1:]
                        if CUBE_AREA[0] <= area <= CUBE_AREA[1]]
    return found


def seen_layout(cubes: dict) -> dict[str, str] | None:
    """ลูกบาศก์ (ก้อนใหญ่สุดของแต่ละสี) → {'TL': สี, ...} · None ถ้าเห็นไม่ครบ 4 สี"""
    best = {c: max(v, key=lambda t: t[2]) for c, v in cubes.items() if v}
    if len(best) != len(HSV):
        return None
    mx = np.median([x for x, _, _ in best.values()])
    my = np.median([y for _, y, _ in best.values()])
    layout = {("T" if y < my else "B") + ("L" if x < mx else "R"): c for c, (x, y, _) in best.items()}
    return layout if len(layout) == len(SLOTS) else None


def top_frame(ds, index: int):
    img = ds[index][TOP_KEY].permute(1, 2, 0).numpy()  # RGB 0-1
    return (img * 255).astype(np.uint8)[:, :, ::-1].copy()  # → BGR 0-255


def short(layout: dict[str, str]) -> str:
    """{'TL': 'red', ...} → 'RG/YB' (แถวบน/แถวล่าง)"""
    return "".join(layout[s][0].upper() for s in SLOTS[:2]) + "/" + "".join(layout[s][0].upper() for s in SLOTS[2:])


def check_episode(ds, e: int, note: dict):
    eps = ds.meta.episodes
    first, last = int(eps[e]["dataset_from_index"]), int(eps[e]["dataset_to_index"]) - 1
    start_img, end_img = top_frame(ds, first), top_frame(ds, last)
    layout = text_to_layout(note["layout"])
    target = note["target"]

    issues, mismatch = [], False
    start_cubes = find_cubes(start_img)
    seen = seen_layout(start_cubes)
    if seen is None:
        missing = [c for c, v in start_cubes.items() if not v]
        issues.append("เฟรมแรก: แยกลูกไม่ออก " + (",".join(missing) or "(ซ้อนช่อง)"))
    elif seen != layout:
        mismatch = True
        issues.append(f"ผังไม่ตรง: ภาพ {short(seen)} notes {short(layout)}")

    on_floor = [c for c, v in find_cubes(end_img).items() if v]
    if target in on_floor or len(on_floor) != len(HSV) - 1:
        issues.append(f"เฟรมท้าย: เห็นลูกบนพื้น {on_floor} (เป้า {target})")
    return issues, mismatch, start_img, end_img


def save_sheets(name: str, flagged) -> list:
    OUT_DIR.mkdir(exist_ok=True)
    rows = []
    for e, note, issues, s, f in flagged:
        h, w = s.shape[:2]
        crop = lambda im: cv2.resize(im[: int(h * TABLE_BOTTOM), int(w * 0.2): int(w * 0.85)], (336, 216))
        row = np.hstack([crop(s), np.full((216, 6, 3), 255, np.uint8), crop(f)])
        text = f"ep{e} T={note['target']} notes {short(text_to_layout(note['layout']))}"
        cv2.putText(row, text, (4, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 4, cv2.LINE_AA)
        cv2.putText(row, text, (4, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
        rows.append(row)
    header = np.full((26, rows[0].shape[1], 3), 40, np.uint8)
    cv2.putText(header, "start (layout)  |  end (target cube in box?)", (6, 18), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (255, 255, 255), 1, cv2.LINE_AA)
    paths = []
    for p in range(0, len(rows), EPS_PER_PAGE):
        path = OUT_DIR / f"layout_{name}_p{p // EPS_PER_PAGE + 1}.png"
        cv2.imwrite(str(path), np.vstack([header, *rows[p:p + EPS_PER_PAGE]]))
        paths.append(path)
    return paths


def main() -> None:
    p = argparse.ArgumentParser(description="ตรวจผังลูกบาศก์ + ลูกเป้าลงกล่อง จากภาพ top (อ่านไฟล์อย่างเดียว)")
    p.add_argument("--name", required=True, help="ชื่อ dataset ใน datasets\\")
    p.add_argument("--start", type=int, default=0, help="เริ่มตรวจที่ ep นี้")
    args = p.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    root = DATASETS_DIR / args.name
    notes_file = notes_path(args.name)
    if not (root / "meta" / "info.json").exists() or not notes_file.exists():
        raise SystemExit(f"❌ ไม่พบ dataset หรือ notes ของ {args.name}")
    with notes_file.open(encoding="utf-8") as f:
        notes = {int(r["episode_index"]): r for r in csv.DictReader(f)}
    if "layout" not in next(iter(notes.values()), {}):
        raise SystemExit("❌ notes ไม่มีคอลัมน์ layout (dataset นี้ไม่ได้อัดด้วย --shuffle-layout)")

    ds = LeRobotDataset(f"{HF_USER}/{args.name}", root=root)
    episodes = range(args.start, ds.num_episodes)
    print(f"dataset {args.name}: ตรวจ ep {args.start}–{ds.num_episodes - 1} ({len(episodes)} ep)")

    flagged, n_ok, n_mismatch = [], 0, 0
    for e in episodes:
        note = notes.get(e)
        if note is None:
            print(f"ep{e:4d} ⚠️ ไม่มีแถวใน notes")
            continue
        issues, mismatch, s, f = check_episode(ds, e, note)
        n_mismatch += mismatch
        if issues:
            flagged.append((e, note, issues, s, f))
            print(f"ep{e:4d} {note['target']:<7}{'❌' if mismatch else '⚠️'} " + " | ".join(issues))
        else:
            n_ok += 1

    print(f"\nสรุป: ✅ {n_ok}/{len(episodes)} ผ่านอัตโนมัติ · ❌ ผังไม่ตรง notes {n_mismatch} · "
          f"⚠️ ตรวจไม่ได้ {len(flagged) - n_mismatch}")
    if flagged:
        print("เปิดดูภาพ ep ที่ติดธง (ซ้าย = เฟรมแรก เทียบกับผังใน notes · ขวา = เฟรมท้าย ลูกเป้าอยู่ในกล่องไหม):")
        for path in save_sheets(args.name, flagged):
            print(f"  {path}")


if __name__ == "__main__":
    main()
