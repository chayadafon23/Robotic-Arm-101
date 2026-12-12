"""อัด dataset งานหยิบลูกบาศก์ใส่กล่อง ด้วย teleop (leader → follower) + กล้อง gripper/top

ใช้ LeRobotDataset (LeRobot 0.7.0) เขียนไฟล์ → B เปิดบน Colab ได้ · loop อัดเขียนเอง

ลำดับ:
  1. ต่อแขน + เช็ก calibration (ไม่ calibrate เอง)
  2. Enter → เปิด torque แล้ว follower ค่อยๆ เคลื่อนไปหาท่า leader เอง (sync, teleop.connect_and_sync)
  3. ต่อกล้อง แล้ววนแต่ละ episode:
       รอ (teleop ทำงาน ไม่บันทึก) → Enter → นับถอยหลัง 5 วิ → อัด 15 วิ → บันทึก
     ปุ่ม (กดที่หน้าต่างภาพหรือ terminal ก็ได้):
       Enter = เริ่ม episode · r = ทิ้ง episode ที่กำลังอัดแล้วอัดใหม่ · q = จบ (ep ที่ยังอัดไม่ครบจะถูกทิ้ง)
  4. จบ: ปิด torque follower (แขนจะตก ให้พยุงไว้)

ตัวอย่าง (รันจาก A:\\Project\\Robotic-Arm-101):
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\record.py ^
        --name so101_cube_to_box_v0 --episodes 5 --gripper-cam 2 --top-cam 1 --scene L1
หมายเลขกล้องต้องเช็กด้วย check_cameras.py + ดูภาพทุกครั้ง (index ไม่ตายตัว)

โหมดหลายสี (แบบ ค — เตรียมไว้ 2026-12-01 · ยังไม่ใช้กับ v1):
    --targets red,yellow,green,blue  → แต่ละ episode สุ่มสีเป้าหมายแบบให้แต่ละสีจำนวนเท่าๆ กัน
                                  (นับรวมของเดิมใน notes ตอน --resume) แสดงสีเป้าบนจอ
                                  task ของ ep = --task-template ที่แทน {color} ด้วยสีนั้น (ใช้กับ SmolVLA)
                                  ตอนรอ Enter กด n = เปลี่ยนเป็นสีอื่น
    --shuffle-layout           → (ใช้คู่กับ --targets 4 สี) สุ่มว่าลูกบาศก์สีไหนวางช่องไหนใน 4 ช่องกลาง
                                  (TL TR BL BR ตามภาพกล้อง top) ทุก ep แล้ววาดผังมุมขวาล่างของจอ
                                  ลูกสีเป้าจะวนไปทุกช่องเท่าๆ กัน → สีไม่ผูกกับตำแหน่ง · ผังไม่ซ้ำ ep ก่อน
                                  ตอนรอ Enter กด l = สุ่มผังใหม่ (สีเป้าเดิม) · จดผังลง notes คอลัมน์ layout
    --task "..."               → task ตายตัวทั้ง dataset (เช่น ACT แยกชุดละสี)
    ไม่ใส่ทั้งคู่ = TASK เดิมตามสัญญาข้อมูล v1
"""

import argparse
import csv
import msvcrt
import random
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from lerobot.cameras.configs import Cv2Backends
from lerobot.cameras.opencv import OpenCVCameraConfig
from lerobot.datasets import LeRobotDataset, VideoEncodingManager
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.utils.feature_utils import build_dataset_frame, combine_feature_dicts, hw_to_dataset_features

from teleop import connect_and_sync

# ---------- ค่าตามสัญญาข้อมูล (ห้ามเปลี่ยนเองโดยไม่ตกลงกับ B) ----------
TASK = "pick the cube and put it in the box"
HF_USER = "so101-little-team"  # HF organization (private) ของทีม A+B · ตัดสิน 2026-11-30
FPS = 30
WIDTH, HEIGHT = 640, 480
EPISODE_SECONDS = 15
# ---------- ค่าของเครื่องมือ ----------
COUNTDOWN_SECONDS = 5
LOW_HZ_WARNING = 27.0
DATASETS_DIR = Path(__file__).resolve().parent.parent / "datasets"
WINDOW = "record - gripper | top"


# ---------- แขน / กล้อง ----------

def make_devices(args):
    def cam(index):
        return OpenCVCameraConfig(index_or_path=index, width=WIDTH, height=HEIGHT, fps=FPS,
                                  backend=Cv2Backends.DSHOW)

    leader = SO101Leader(SO101LeaderConfig(port=args.leader_port, id=args.leader_id))
    follower = SO101Follower(SO101FollowerConfig(
        port=args.follower_port, id=args.follower_id,
        cameras={"gripper": cam(args.gripper_cam), "top": cam(args.top_cam)}))
    return leader, follower


# ---------- dataset ----------

def open_dataset(args, follower) -> LeRobotDataset:
    repo_id = f"{HF_USER}/{args.name}"  # ตรงตัว ไม่เติมวันเวลา
    root = DATASETS_DIR / args.name
    features = combine_feature_dicts(
        hw_to_dataset_features(follower.action_features, "action", use_video=True),
        hw_to_dataset_features(follower.observation_features, "observation", use_video=True),
    )
    threads = 4 * len(follower.cameras)
    if args.resume:
        if not root.exists():
            raise SystemExit(f"❌ --resume แต่ไม่มีโฟลเดอร์ {root}")
        dataset = LeRobotDataset.resume(repo_id, root=root, image_writer_threads=threads,
                                        streaming_encoding=True)
        # ตรวจว่า dataset เดิมเข้ากับการตั้งค่าตอนนี้ (fps / ชื่อกล้อง / ขนาดภาพ / ข้อต่อ)
        if dataset.fps != FPS:
            raise SystemExit(f"❌ dataset เดิม fps={dataset.fps} ไม่ตรงกับ {FPS}")
        for key, ft in features.items():
            old = dataset.features.get(key)
            if old is None or tuple(old["shape"]) != tuple(ft["shape"]) or old.get("names") != ft["names"]:
                raise SystemExit(f"❌ dataset เดิมไม่ตรงกันที่ '{key}': เดิม={old} ตอนนี้={ft}")
        print(f"อัดต่อจาก {dataset.num_episodes} episode ที่มีอยู่")
    else:
        if root.exists():
            raise SystemExit(f"❌ มี {root} อยู่แล้ว · ใช้ชื่อใหม่ หรือใส่ --resume เพื่ออัดต่อ")
        dataset = LeRobotDataset.create(repo_id, FPS, features=features, root=root,
                                        robot_type=follower.robot_type, use_videos=True,
                                        image_writer_threads=threads,
                                        # บีบวิดีโอไปพร้อมกับตอนอัด → save_episode ~1 วิ แทนค้าง ~50 วิ
                                        # (วัด 2026-11-30: ปกติ 53 วิ / streaming 1.1 วิ, Hz 29.5 → 28.9)
                                        streaming_encoding=True)
    return dataset


NOTE_COLUMNS = ["episode_index", "scene", "recorded_at", "frames", "hz"]
TARGET_COLUMNS = NOTE_COLUMNS + ["target", "task"]  # โหมดหลายสี
LAYOUT_COLUMNS = TARGET_COLUMNS + ["layout"]  # โหมดหลายสี + สุ่มผังวางลูกบาศก์


def notes_path(name: str) -> Path:
    return DATASETS_DIR / f"{name}_notes.csv"


def notes_columns(multi_color: bool, layout: bool) -> list[str]:
    if layout:
        return LAYOUT_COLUMNS
    return TARGET_COLUMNS if multi_color else NOTE_COLUMNS


def check_notes_format(name: str, multi_color: bool, layout: bool = False) -> None:
    """กัน notes เดิมกับโหมดใหม่ปนกัน (เช่น resume v1 ด้วย --targets หรือ resume pilot ด้วย --shuffle-layout)"""
    path = notes_path(name)
    if not path.exists():
        return
    with path.open(encoding="utf-8") as f:
        header = next(csv.reader(f), [])
    if header and header != notes_columns(multi_color, layout):
        mode = ("หลายสี + สุ่มผัง (--shuffle-layout)" if layout
                else "หลายสี (--targets)" if multi_color else "สีเดียว")
        raise SystemExit(f"❌ notes เดิม {path.name} มีคอลัมน์ {header} ไม่ตรงกับโหมด{mode}")


def target_counts(name: str, colors: list[str]) -> dict[str, int]:
    counts = {c: 0 for c in colors}
    path = notes_path(name)
    if path.exists():
        with path.open(encoding="utf-8") as f:
            for row in csv.DictReader(f):
                if row.get("target") in counts:
                    counts[row["target"]] += 1
    return counts


def pick_target(counts: dict[str, int], exclude: str | None = None) -> str:
    """เลือกสีที่อัดน้อยที่สุด (เสมอกันสุ่ม) → จำนวนแต่ละสีเท่ากันและลำดับไม่ซ้ำรูปแบบ"""
    pool = {c: n for c, n in counts.items() if c != exclude} or counts
    low = min(pool.values())
    return random.choice([c for c, n in pool.items() if n == low])


# ---------- สุ่มผังวางลูกบาศก์ (--shuffle-layout) ----------
# 4 ช่องกลางโต๊ะ เรียกตามภาพกล้อง top: T = บน, B = ล่าง, L = ซ้าย, R = ขวา
SLOTS = ["TL", "TR", "BL", "BR"]


def layout_to_text(layout: dict[str, str]) -> str:
    """{'TL': 'blue', ...} → 'TL:blue TR:yellow BL:red BR:green' (รูปแบบที่จดใน notes)"""
    return " ".join(f"{s}:{layout[s]}" for s in SLOTS)


def text_to_layout(text: str) -> dict[str, str]:
    return dict(part.split(":", 1) for part in text.split()) if text else {}


def target_slot_counts(name: str, colors: list[str]) -> dict[str, dict[str, int]]:
    """จาก notes: สีเป้าแต่ละสีเคยอยู่ช่องไหนกี่ครั้ง (ใช้ตอน --resume ให้ยังสมดุล)"""
    counts = {c: {s: 0 for s in SLOTS} for c in colors}
    path = notes_path(name)
    if path.exists():
        with path.open(encoding="utf-8") as f:
            for row in csv.DictReader(f):
                target = row.get("target")
                layout = text_to_layout(row.get("layout") or "")
                slot = next((s for s, c in layout.items() if c == target), None)
                if target in counts and slot in counts[target]:
                    counts[target][slot] += 1
    return counts


def pick_layout(target: str, colors: list[str], slot_counts: dict[str, dict[str, int]],
                previous: dict[str, str] | None = None) -> dict[str, str]:
    """สีเป้าไปช่องที่สีนี้เคยอยู่น้อยที่สุด (เสมอกันสุ่ม) · สีอื่นสุ่มลงช่องที่เหลือ · ไม่ซ้ำผังก่อนหน้า"""
    per_slot = slot_counts[target]
    low = min(per_slot.values())
    target_slot = random.choice([s for s, n in per_slot.items() if n == low])
    others = [c for c in colors if c != target]
    free = [s for s in SLOTS if s != target_slot]
    for _ in range(50):
        random.shuffle(others)
        layout = {target_slot: target, **dict(zip(free, others))}
        if layout != previous:
            break
    return {s: layout[s] for s in SLOTS}


# BGR สำหรับวาดผังบนจอ
DRAW_COLORS = {"red": (40, 40, 230), "yellow": (0, 220, 255), "green": (40, 170, 40), "blue": (230, 120, 0)}


def draw_layout(view, layout: dict[str, str], target: str | None) -> None:
    """วาดผัง 2×2 ที่มุมขวาล่างของจอ (ทับภาพ top · เฉพาะหน้าจอ ไม่ได้เข้า dataset)"""
    cell, gap = 60, 8
    h, w = view.shape[:2]
    x0, y0 = w - 2 * cell - gap - 20, h - 2 * cell - gap - 20
    cv2.rectangle(view, (x0 - 10, y0 - 40), (w - 10, h - 10), (40, 40, 40), -1)
    cv2.putText(view, "PLACE (top view)", (x0 - 5, y0 - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1, cv2.LINE_AA)
    for i, slot in enumerate(SLOTS):
        r, c = divmod(i, 2)
        x, y = x0 + c * (cell + gap), y0 + r * (cell + gap)
        color = layout[slot]
        cv2.rectangle(view, (x, y), (x + cell, y + cell), DRAW_COLORS.get(color, (160, 160, 160)), -1)
        if color == target:
            cv2.rectangle(view, (x - 4, y - 4), (x + cell + 4, y + cell + 4), (255, 255, 255), 3)
        cv2.putText(view, color[0].upper(), (x + 18, y + 42), cv2.FONT_HERSHEY_SIMPLEX, 1.2,
                    (0, 0, 0), 3, cv2.LINE_AA)


def append_note(name: str, episode_index: int, scene: str, frames: int, hz: float,
                target: str | None = None, task: str | None = None, layout: str | None = None) -> None:
    path = notes_path(name)
    new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new:
            w.writerow(notes_columns(bool(target), layout is not None))
        row = [episode_index, scene, datetime.now().isoformat(timespec="seconds"), frames, f"{hz:.1f}"]
        if target:
            row += [target, task]
        if layout is not None:
            row.append(layout)
        w.writerow(row)


# ---------- จอภาพ + ปุ่ม ----------

def show(obs, lines: list[str], color=(255, 255, 255), big: str | None = None,
         layout: dict[str, str] | None = None, target: str | None = None) -> None:
    """แสดงภาพ gripper | top คู่กัน พร้อมข้อความ (ภาพจาก LeRobot เป็น RGB → แปลงเป็น BGR เฉพาะตอนแสดง)
    view เป็นสำเนา → สิ่งที่วาดไม่เข้า dataset"""
    view = cv2.cvtColor(np.hstack([obs["gripper"], obs["top"]]), cv2.COLOR_RGB2BGR)
    if layout:
        draw_layout(view, layout, target)
    for i, text in enumerate(lines):
        y = 30 + i * 30
        cv2.putText(view, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(view, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2, cv2.LINE_AA)
    if big:
        cv2.putText(view, big, (560, 300), cv2.FONT_HERSHEY_SIMPLEX, 5, (0, 255, 255), 10, cv2.LINE_AA)
    cv2.imshow(WINDOW, view)


# ปุ่มเดียวกันบนคีย์บอร์ดภาษาไทย (เกษมณี): R = พ, Q = ๆ, N = ื, L = ส
KEY_MAP = {"\r": "enter", "\n": "enter", "r": "r", "พ": "r", "q": "q", "ๆ": "q", "n": "n", "ื": "n",
           "l": "l", "ส": "l"}


def read_key() -> str | None:
    """อ่านปุ่มจากหน้าต่างภาพ (cv2) หรือ terminal (msvcrt) · คืน 'enter', 'r', 'q', 'n', 'l' หรือ None
    รับได้ทั้งคีย์บอร์ดภาษาอังกฤษและไทย (ลืมเปลี่ยนภาษาก็กดได้) และ Caps Lock"""
    k = cv2.waitKeyEx(1)  # ต้องเรียกทุกเฟรมเพื่อให้หน้าต่างภาพอัปเดตด้วย
    ch = None
    if k != -1:
        code = k & 0xFFFF
        if 0xA1 <= code <= 0xFB:
            # หน้าต่าง OpenCV เป็นแบบ ANSI → ตัวอักษรไทยมาเป็นรหัส TIS-620 (cp874) ไม่ใช่ Unicode
            # (ทดสอบ 2026-12-08: พ → 0xBE, ๆ → 0xE6) จึงต้องแปลงกลับก่อนเทียบ KEY_MAP
            ch = bytes([code]).decode("cp874", errors="ignore") or None
        else:
            try:
                ch = chr(code)
            except ValueError:
                ch = None
    elif msvcrt.kbhit():
        ch = msvcrt.getwch()
    return KEY_MAP.get(ch.lower()) if ch else None


# ---------- loop หลัก ----------

CAMERA_WAIT_S = 2.0  # ภาพเก่าเกินนานกว่านี้ = กล้องหลุดจริง → หยุด
stale_count = 0  # จำนวนครั้งที่ภาพจากกล้องเก่า (นับต่อ episode)


def get_observation_patient(follower):
    """อ่าน follower + กล้อง · ถ้าภาพเก่าเกิน 0.5 วิ (TimeoutError จาก LeRobot) ให้รอภาพใหม่แทนการหยุด

    เกิดทุกต้น episode: ตอน add_frame เฟรมแรก LeRobot สร้างตัวบีบวิดีโอ (streaming) ใหม่
    ซึ่งบล็อกเธรดอ่านกล้องไปราวครึ่งวินาที (พบ 2026-11-30)
    """
    global stale_count
    deadline = time.perf_counter() + CAMERA_WAIT_S
    while True:
        try:
            return follower.get_observation()
        except TimeoutError:
            stale_count += 1
            if time.perf_counter() > deadline:
                raise TimeoutError(f"กล้องไม่ส่งภาพใหม่นานเกิน {CAMERA_WAIT_S:.0f} วิ — เช็กสาย USB กล้อง")
            cv2.waitKey(1)
            time.sleep(0.02)


def tick(leader, follower):
    """1 รอบ teleop: อ่านกล้อง+มุม follower → อ่าน leader → สั่ง follower"""
    obs = get_observation_patient(follower)
    action = leader.get_action()
    follower.send_action(action)
    return obs, action


def pace(t0: float) -> None:
    time.sleep(max(0.0, 1.0 / FPS - (time.perf_counter() - t0)))


def record_session(args, leader, follower, dataset) -> None:
    global stale_count
    target = dataset.num_episodes + args.episodes
    scene = f"scene {args.scene}" if args.scene else ""
    last_msg = ""  # ข้อความผลของ episode ก่อน แสดงบนหน้าต่างภาพตอนรอ
    colors = args.targets
    counts = target_counts(args.name, colors) if colors else {}
    use_layout = args.shuffle_layout
    slot_counts = target_slot_counts(args.name, colors) if use_layout else {}
    color = None  # สีเป้าของ ep นี้ (คงเดิมถ้ากด r อัดใหม่)
    layout = None  # ผังวางลูกบาศก์ของ ep นี้ (คงเดิมถ้ากด r อัดใหม่)
    prev_layout = None  # ผังของ ep ที่บันทึกล่าสุด (กันสุ่มได้ซ้ำ)
    while dataset.num_episodes < target:
        ep = dataset.num_episodes
        label = f"EP {ep} ({ep - target + args.episodes + 1}/{args.episodes})"
        if colors and color is None:
            color = pick_target(counts)
        if use_layout and layout is None:
            layout = pick_layout(color, colors, slot_counts, prev_layout)
        task = args.task_template.format(color=color) if colors else args.task
        big_target = color.upper() if color else None
        count_text = "  ".join(f"{c}:{n}" for c, n in counts.items())
        layout_keys = ", L new layout" if use_layout else ""

        # รอ Enter (teleop ทำงาน ไม่บันทึก) — ใช้ช่วงนี้จัดฉาก/พาแขนกลับท่าเริ่ม
        while True:
            t0 = time.perf_counter()
            obs, _ = tick(leader, follower)
            if colors:
                show(obs, [f"{label} TARGET = {big_target} - ENTER start, N other color{layout_keys}, Q quit",
                           f"{scene}  saved {count_text}", last_msg], big=big_target,
                     layout=layout, target=color)
            else:
                show(obs, [f"{label} READY - ENTER start, Q quit", scene, last_msg])
            key = read_key()
            if key == "enter":
                break
            if key == "q":
                return
            if key == "n" and colors:
                color = pick_target(counts, exclude=color)
                task = args.task_template.format(color=color)
                big_target = color.upper()
                if use_layout:  # สีเป้าเปลี่ยน → จัดผังใหม่ให้ช่องของสีเป้ายังสมดุล
                    layout = pick_layout(color, colors, slot_counts, prev_layout)
            if key == "l" and use_layout:
                layout = pick_layout(color, colors, slot_counts, layout)
            pace(t0)

        # นับถอยหลัง
        start = time.perf_counter()
        while (left := COUNTDOWN_SECONDS - (time.perf_counter() - start)) > 0:
            t0 = time.perf_counter()
            obs, _ = tick(leader, follower)
            show(obs, [f"{label} starting..." + (f" TARGET = {big_target}" if colors else ""), scene],
                 big=str(int(left) + 1), layout=layout, target=color)
            if read_key() == "q":
                return
            pace(t0)

        # อัด
        stale_count = 0
        frames, discarded = 0, False
        start = time.perf_counter()
        while (elapsed := time.perf_counter() - start) < EPISODE_SECONDS:
            t0 = time.perf_counter()
            obs, action = tick(leader, follower)
            frame = {**build_dataset_frame(dataset.features, obs, "observation"),
                     **build_dataset_frame(dataset.features, action, "action"),
                     "task": task}
            dataset.add_frame(frame)
            frames += 1
            hz = frames / max(elapsed, 1e-6)
            show(obs, [f"{label} REC {EPISODE_SECONDS - elapsed:4.1f}s  {hz:4.1f} Hz"
                       + (f"  TARGET = {big_target}" if colors else ""), "R redo  Q quit"],
                 color=(80, 80, 255))
            key = read_key()
            if key in ("r", "q"):
                dataset.clear_episode_buffer()
                discarded = True
                print(f"🗑️  ทิ้ง {label} ({frames} เฟรม)")
                last_msg = f"DISCARDED EP {ep} (R) - not saved, record again"
                if key == "q":
                    return
                break
            pace(t0)
        if discarded:
            continue

        hz = frames / (time.perf_counter() - start)
        dataset.save_episode()
        append_note(args.name, ep, args.scene, frames, hz, target=color, task=task if colors else None,
                    layout=layout_to_text(layout) if use_layout else None)
        warn = f"  ⚠️ ต่ำกว่า {LOW_HZ_WARNING:.0f} Hz" if hz < LOW_HZ_WARNING else ""
        stale = f", กล้องสะดุด {stale_count} ครั้ง" if stale_count else ""
        tgt = f" [{color}]" if colors else ""
        print(f"✅ บันทึก episode {ep}{tgt}: {frames} เฟรม, {hz:.1f} Hz{stale}{warn}")
        last_msg = (f"SAVED EP {ep}{tgt}: {frames} frames, {hz:.1f} Hz"
                    + (f", cam stalls {stale_count}" if stale_count else ""))
        if colors:
            counts[color] += 1
        if use_layout:
            slot_counts[color][next(s for s, c in layout.items() if c == color)] += 1
            prev_layout, layout = layout, None
        if colors:
            color = None


def main() -> None:
    p = argparse.ArgumentParser(description="อัด dataset หยิบลูกบาศก์ใส่กล่อง (LeRobot 0.7.0)")
    p.add_argument("--name", required=True, help="ชื่อ dataset เช่น so101_cube_to_box_v0")
    p.add_argument("--episodes", type=int, required=True, help="จำนวน episode ที่จะอัดรอบนี้")
    p.add_argument("--gripper-cam", type=int, required=True, help="index กล้องบนแขน (เช็กก่อนทุกครั้ง)")
    p.add_argument("--top-cam", type=int, required=True, help="index กล้องด้านบน (เช็กก่อนทุกครั้ง)")
    p.add_argument("--scene", default="", help="ชื่อฉาก/แสง เช่น L1 (จดลง notes)")
    p.add_argument("--resume", action="store_true", help="อัดต่อจาก dataset เดิม")
    p.add_argument("--task", default=TASK, help="task ตายตัวทั้ง dataset (ค่าเริ่มต้น = สัญญาข้อมูล v1)")
    p.add_argument("--targets", default="", help="โหมดหลายสี เช่น red,yellow,blue (สุ่มสีเป้าต่อ ep แบบสมดุล)")
    p.add_argument("--task-template", default="pick the {color} cube and put it in the {color} box",  # สัญญา v2
                   help="task ของโหมดหลายสี ต้องมี {color}")
    p.add_argument("--shuffle-layout", action="store_true",
                   help="สุ่มช่องวางลูกบาศก์ 4 สีทุก ep (ต้องใช้กับ --targets 4 สี) แสดงผังบนจอ + จดลง notes")
    p.add_argument("--leader-port", default="COM3")
    p.add_argument("--leader-id", default="my_leader_arm")
    p.add_argument("--follower-port", default="COM7")
    p.add_argument("--follower-id", default="my_awesome_follower_arm")
    args = p.parse_args()
    if args.gripper_cam == args.top_cam:
        raise SystemExit("❌ --gripper-cam กับ --top-cam ต้องเป็นคนละตัว")
    args.targets = [c.strip().lower() for c in args.targets.split(",") if c.strip()]
    if args.targets:
        if len(set(args.targets)) != len(args.targets) or len(args.targets) < 2:
            raise SystemExit("❌ --targets ต้องมีอย่างน้อย 2 สีและไม่ซ้ำกัน")
        if "{color}" not in args.task_template:
            raise SystemExit("❌ --task-template ต้องมี {color}")
        if args.task != TASK:
            raise SystemExit("❌ ใช้ --task กับ --targets พร้อมกันไม่ได้")
    if args.shuffle_layout and len(args.targets) != len(SLOTS):
        raise SystemExit(f"❌ --shuffle-layout ต้องใช้กับ --targets {len(SLOTS)} สีพอดี (มี {len(SLOTS)} ช่องวาง)")
    check_notes_format(args.name, bool(args.targets), args.shuffle_layout)  # เช็กก่อนต่อแขน

    leader, follower = make_devices(args)
    torque_on = False
    try:
        ok, torque_on = connect_and_sync(leader, follower, FPS)
        if not ok:
            return
        for cam in follower.cameras.values():
            cam.connect()
        dataset = open_dataset(args, follower)
        with VideoEncodingManager(dataset):  # จบ/พังกลางทาง → encode วิดีโอที่ค้าง + finalize ให้
            record_session(args, leader, follower, dataset)
        print(f"\nจบ · dataset มี {dataset.num_episodes} episode ที่ {dataset.root}")
    except KeyboardInterrupt:
        print("\nหยุดด้วย Ctrl+C")
    finally:
        if torque_on:
            print("ปิด torque follower (พยุงแขนไว้)")
        follower.bus.disconnect(disable_torque=True)
        leader.bus.disconnect(disable_torque=False)
        for cam in follower.cameras.values():
            if cam.is_connected:
                cam.disconnect()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
