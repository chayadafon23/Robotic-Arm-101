"""เช็กกล้องก่อนอัด: เปิดทีละตัว วัดขนาดภาพ/FPS/ความสว่าง แล้วบันทึกภาพไว้ให้ดูว่าตัวไหนคือตัวไหน

ไม่ต่อแขน ไม่ใช้ LeRobot ใช้แค่ OpenCV · เปิดกล้องทีละตัว (ไม่เปิดพร้อมกัน)

รันจาก A:\\Project\\Robotic-Arm-101:
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\check_cameras.py
ตัวเลือก:
    --cameras 1 2          index ที่จะเช็ก (ค่าเริ่มต้น 1 2)
    --width 640 --height 480 --fps 30   (ค่าเริ่มต้น = ขนาดที่ใช้อัด dataset)
    --fourcc MJPG          บังคับรูปแบบภาพ (ลองเมื่อ FPS ไม่ถึง)
"""

import argparse
import time
from pathlib import Path

import cv2

BACKEND_DSHOW = cv2.CAP_DSHOW  # = 700 ตัวเดียวกับที่ใช้ตอนอัด
WARMUP_FRAMES = 60  # ทิ้งเฟรมแรกๆ ให้ white balance / exposure นิ่ง
MEASURE_SECONDS = 3.0  # ช่วงวัด FPS จริง
DARK_THRESHOLD = 15  # ความสว่างเฉลี่ย (0-255) ต่ำกว่านี้ถือว่าภาพดำ
OUT_DIR = Path(__file__).parent / "out"


def check_one(index: int, width: int, height: int, fps: int, fourcc: str | None) -> bool:
    """เปิดกล้อง 1 ตัว คืนค่า True ถ้าผ่านทุกข้อ"""
    print(f"\n=== กล้อง index {index} ===")
    cap = cv2.VideoCapture(index, BACKEND_DSHOW)
    if not cap.isOpened():
        print("  ❌ เปิดไม่ได้ (ไม่มีกล้องที่ index นี้ หรือมีโปรแกรมอื่นใช้อยู่)")
        return False

    try:
        # ขอขนาด/FPS ที่ต้องการ (กล้องอาจให้ไม่ตรง จึงต้องอ่านกลับจากภาพจริง)
        if fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)

        # 1) warm-up
        for _ in range(WARMUP_FRAMES):
            cap.read()

        # 2) วัด FPS จริง + นับเฟรมที่อ่านไม่ได้
        frames, failed, last = 0, 0, None
        start = time.perf_counter()
        while time.perf_counter() - start < MEASURE_SECONDS:
            ok, frame = cap.read()
            if ok and frame is not None:
                frames += 1
                last = frame
            else:
                failed += 1
        measured_fps = frames / (time.perf_counter() - start)
    finally:
        cap.release()

    if last is None:
        print("  ❌ เปิดได้แต่อ่านภาพไม่ได้เลย")
        return False

    # 3) ตรวจผล
    got_h, got_w = last.shape[:2]
    brightness = float(last.mean())
    size_ok = (got_w, got_h) == (width, height)
    fps_ok = measured_fps >= fps * 0.9  # ยอมให้ต่ำกว่าเป้าได้ 10%
    bright_ok = brightness >= DARK_THRESHOLD

    print(f"  ขนาดภาพ  : {got_w}x{got_h}  {'✅' if size_ok else f'❌ (ขอ {width}x{height})'}")
    print(f"  FPS จริง : {measured_fps:.1f}  {'✅' if fps_ok else f'❌ (เป้า {fps})'}")
    print(f"  ความสว่าง: {brightness:.0f}/255  {'✅' if bright_ok else '❌ ภาพดำ/มืดเกิน'}")
    if failed:
        print(f"  ⚠️ อ่านเฟรมพลาด {failed} ครั้งระหว่างวัด")

    # 4) บันทึกภาพ (OpenCV ให้ภาพเป็น BGR และ imwrite ก็รับ BGR จึงไม่ต้องแปลงสี)
    OUT_DIR.mkdir(exist_ok=True)
    out_path = OUT_DIR / f"cam_{index}.png"
    cv2.imwrite(str(out_path), last)
    print(f"  ภาพ      : {out_path}")

    return size_ok and fps_ok and bright_ok and failed == 0


def main() -> None:
    parser = argparse.ArgumentParser(description="เช็กกล้องทีละตัว (OpenCV, DSHOW)")
    parser.add_argument("--cameras", type=int, nargs="+", default=[1, 2])
    parser.add_argument("--width", type=int, default=640)  # ตรงกับสัญญาข้อมูล (640x480)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--fourcc", default=None, help="เช่น MJPG")
    args = parser.parse_args()

    results = {}
    for index in args.cameras:
        results[index] = check_one(index, args.width, args.height, args.fps, args.fourcc)

    print("\n=== สรุป ===")
    for index, ok in results.items():
        print(f"  index {index}: {'ผ่าน ✅' if ok else 'ไม่ผ่าน ❌'}")
    print("เปิดภาพใน arm_tools\\out\\ แล้วยืนยันเอง: ตัวไหนเห็นจากปากคีบ (--gripper-cam) ตัวไหนเห็นโต๊ะจากด้านบน (--top-cam)"
          " · ล่าสุด 2026-11-29: 1 = top, 2 = gripper")
    if not all(results.values()):
        print("\n*** มีกล้องไม่ผ่าน — หยุด ห้ามอัด จนกว่าจะแก้ ***")


if __name__ == "__main__":
    main()
