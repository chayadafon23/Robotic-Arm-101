"""Teleop SO-101: leader (COM3) สั่ง follower (COM7)

มี 2 โหมด — ลองโหมด --watch ก่อนเสมอ

  --watch   ไม่ขยับแขน ไม่แตะ torque: เช็ก calibration ทั้ง 2 แขน แล้วแสดงมุม leader/follower สด
            + ส่วนต่าง ใช้ดูว่า calibration เดิมของ leader ใช้ได้ไหม (ขยับ leader ด้วยมือแล้วดูตัวเลข)
  (ปกติ)    teleop จริง: กด Enter → follower ค่อยๆ เคลื่อนไปหาท่า leader เอง → แล้วตาม leader ปกติ

ความปลอดภัย:
  - ไม่ calibrate และไม่เขียน calibration ลงมอเตอร์ ถ้าค่าในมอเตอร์ไม่ตรงไฟล์ → แจ้งแล้วหยุด
  - ก่อนเปิด torque ของ follower ตั้ง Goal_Position = ตำแหน่งปัจจุบัน กันแขนกระตุก
  - ช่วงเริ่ม (sync) เป้าหมายเลื่อนไปหา leader ทีละ SYNC_STEP_DEG ต่อรอบ (≈45°/วิ) · เกิน SYNC_TIMEOUT_S → หยุด
  - (ไม่จำกัดก้าวต่อรอบ และไม่จำกัด wrist_roll — ผู้ใช้ตัดออก 2026-11-29)
  - กด Ctrl+C เพื่อหยุด → follower ปิด torque (แขนจะตก ให้พยุงไว้)

รันจาก A:\\Project\\Robotic-Arm-101:
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\teleop.py --watch
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\teleop.py
"""

import argparse
import os
import time

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
START_TOLERANCE_DEG = 10.0  # ใช้แค่ทำเครื่องหมาย ⚠️ ในตาราง (ข้อที่ห่างเกินนี้)
SYNC_STEP_DEG = 1.5  # ช่วง sync: เป้าหมายเลื่อนได้ไม่เกินนี้ต่อรอบ (30 รอบ/วิ ≈ 45°/วิ)
SYNC_TIMEOUT_S = 20.0  # sync นานเกินนี้ (เช่น ติดสิ่งกีดขวาง) → หยุด


# ---------- ส่วนช่วย ----------

def calibration_problems(name: str, device) -> list[str]:
    """เทียบ calibration ในมอเตอร์กับไฟล์ คืนรายการข้อที่ไม่ตรง (ว่าง = ตรงทั้งหมด)"""
    if not device.calibration:
        return [f"{name}: ไม่พบไฟล์ calibration ที่ {device.calibration_fpath}"]
    if device.bus.is_calibrated:
        return []
    in_motor = device.bus.read_calibration()
    problems = []
    for motor, from_file in device.calibration.items():
        m = in_motor.get(motor)
        if m is None:
            problems.append(f"{name}.{motor}: อ่านค่าจากมอเตอร์ไม่ได้")
            continue
        for field in ("homing_offset", "range_min", "range_max"):
            a, b = getattr(from_file, field), getattr(m, field)
            if a != b:
                problems.append(f"{name}.{motor}.{field}: ไฟล์={a} มอเตอร์={b}")
    return problems or [f"{name}: ไม่ตรง (ไม่ทราบช่อง)"]


def read_positions(device) -> dict[str, float]:
    """อ่านมุมปัจจุบัน (องศา, gripper 0-100) ผ่าน bus โดยไม่สั่งอะไร"""
    return device.bus.sync_read("Present_Position")


def print_table(leader_pos: dict, follower_pos: dict) -> float:
    """พิมพ์ตาราง leader / follower / ส่วนต่าง คืนส่วนต่างที่มากที่สุด"""
    lines, worst = [], 0.0
    for j in JOINTS:
        lv, fv = leader_pos[j], follower_pos[j]
        diff = lv - fv
        worst = max(worst, abs(diff))
        flag = " ⚠️" if abs(diff) > START_TOLERANCE_DEG else ""
        lines.append(f"  {j:<14}{lv:>8.1f}{fv:>10.1f}{diff:>9.1f}{flag}")
    os.system("cls" if os.name == "nt" else "clear")  # ล้างจอ (ANSI ใช้ไม่ได้ในบาง terminal ของ Windows)
    print(f"  {'joint':<14}{'leader':>8}{'follower':>10}{'diff':>9}")
    print("\n".join(lines))
    print(f"\n  ส่วนต่างมากสุด {worst:.1f}°")
    print("  (Ctrl+C เพื่อหยุด)")
    return worst


def connect_and_sync(leader, follower, fps: int = 30) -> tuple[bool, bool]:
    """ต่อแขน → เช็ก calibration → Enter → เปิด torque → พา follower ไปหาท่า leader ช้าๆ

    คืน (สำเร็จไหม, torque ของ follower เปิดอยู่ไหม) · ใช้ร่วมกับ record.py
    """
    leader.bus.connect()
    follower.bus.connect()
    problems = calibration_problems("leader", leader) + calibration_problems("follower", follower)
    if problems:
        print("❌ calibration ในมอเตอร์ไม่ตรงกับไฟล์ — ไม่เริ่ม:")
        print("\n".join("   " + p for p in problems))
        return False, False

    print_table(read_positions(leader), read_positions(follower))
    input("\nเคลียร์ทางรอบ follower แล้วกด Enter → follower จะค่อยๆ เคลื่อนไปหาท่าของ leader ")

    # ตั้งเป้าหมาย = ตำแหน่งปัจจุบัน ก่อนเปิด torque กันแขนกระตุก
    command = read_positions(follower)
    follower.bus.sync_write("Goal_Position", command)
    leader.configure()    # leader: ปิด torque, โหมด position
    follower.configure()  # follower: ตั้ง PID/โหมด แล้วเปิด torque (ค้างท่าปัจจุบัน)

    # sync: เลื่อนเป้าหมายจากจุดเดิมไปหา leader ทีละไม่เกิน SYNC_STEP_DEG
    # (เลื่อนจากเป้าหมายรอบก่อน ไม่ใช่จากตำแหน่งที่วัดได้ → ไม่ติดเพราะแขนห้อยตามแรงโน้มถ่วง)
    print("sync: follower กำลังเคลื่อนไปหา leader (ขยับ leader ได้ follower จะตามไป)...")
    start = last_print = time.perf_counter()
    while True:
        t0 = time.perf_counter()
        target = read_positions(leader)
        remaining = 0.0
        for j in JOINTS:
            delta = target[j] - command[j]
            remaining = max(remaining, abs(delta))
            command[j] += max(-SYNC_STEP_DEG, min(SYNC_STEP_DEG, delta))
        follower.bus.sync_write("Goal_Position", command)
        if remaining <= SYNC_STEP_DEG:  # รอบนี้ถึงเป้าแล้ว
            print("✅ sync เสร็จ follower อยู่ท่าเดียวกับ leader")
            return True, True
        if t0 - start > SYNC_TIMEOUT_S:
            print(f"❌ sync เกิน {SYNC_TIMEOUT_S:.0f} วิ ยังห่าง {remaining:.1f}° — หยุด (ติดอะไรอยู่ไหม?)")
            return False, True
        if t0 - last_print > 0.5:
            print(f"   เหลือห่างสุด {remaining:.1f}°")
            last_print = t0
        time.sleep(max(0.0, 1.0 / fps - (time.perf_counter() - t0)))


# ---------- โหมด --watch ----------

def run_watch(leader, follower) -> None:
    # ต่อแค่ bus (ไม่เรียก connect()/configure() ของ LeRobot → ไม่แตะ torque ไม่เขียนค่าใดๆ)
    leader.bus.connect()
    follower.bus.connect()
    try:
        problems = calibration_problems("leader", leader) + calibration_problems("follower", follower)
        if problems:
            print("❌ calibration ในมอเตอร์ไม่ตรงกับไฟล์:")
            print("\n".join("   " + p for p in problems))
            print("\nยังไม่ได้เขียนอะไรลงมอเตอร์ · ตัดสินใจก่อนว่าจะเขียนค่าจากไฟล์ หรือ calibrate ใหม่")
            return
        print("✅ calibration ตรงกับไฟล์ทั้ง leader และ follower — กำลังแสดงมุมสด...")
        time.sleep(1.5)
        while True:
            print_table(read_positions(leader), read_positions(follower))
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nหยุดแล้ว")
    finally:
        leader.bus.disconnect(disable_torque=False)
        follower.bus.disconnect(disable_torque=False)


# ---------- โหมด teleop จริง ----------

def run_teleop(leader, follower, fps: int) -> None:
    torque_on = False
    try:
        ok, torque_on = connect_and_sync(leader, follower, fps)
        if not ok:
            return
        print("teleop เริ่มแล้ว · Ctrl+C เพื่อหยุด")

        period = 1.0 / fps
        while True:
            t0 = time.perf_counter()
            follower.send_action(leader.get_action())
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))
    except KeyboardInterrupt:
        print("\nหยุดแล้ว")
    finally:
        if torque_on:
            print("ปิด torque follower (พยุงแขนไว้)")
        follower.bus.disconnect(disable_torque=True)
        leader.bus.disconnect(disable_torque=False)


def main() -> None:
    p = argparse.ArgumentParser(description="Teleop SO-101 (leader → follower)")
    p.add_argument("--watch", action="store_true", help="ดูอย่างเดียว ไม่ขยับแขน")
    p.add_argument("--leader-port", default="COM3")
    p.add_argument("--leader-id", default="my_leader_arm")
    p.add_argument("--follower-port", default="COM7")
    p.add_argument("--follower-id", default="my_awesome_follower_arm")
    p.add_argument("--fps", type=int, default=30)
    args = p.parse_args()

    leader = SO101Leader(SO101LeaderConfig(port=args.leader_port, id=args.leader_id))
    follower = SO101Follower(SO101FollowerConfig(port=args.follower_port, id=args.follower_id))

    if args.watch:
        run_watch(leader, follower)
    else:
        run_teleop(leader, follower, args.fps)


if __name__ == "__main__":
    main()
