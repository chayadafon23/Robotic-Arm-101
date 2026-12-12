"""ดูภาพสดจากกล้องสองตัวคู่กัน (ไม่ต่อแขน ไม่บันทึก dataset)

ใช้จัดฉาก/เช็กมุมกล้อง/แสงก่อนอัดหรือก่อน rollout
- แต่ละกล้องอ่านในเธรดของตัวเอง → กล้องตัวหนึ่งช้า/หลุด อีกตัวไม่ค้าง
- เปิดกล้องใช้เวลาราว 10 วิ (DSHOW ตั้งขนาดภาพช้า วัด 2026-12-02) จอจะขึ้น "opening camera..." ก่อน
- บนภาพ: ชื่อ + index, FPS จริง, ความสว่างเฉลี่ย, ภาพเก่า (STALE) ถ้าไม่มีเฟรมใหม่เกิน 0.5 วิ
- ปุ่ม (คลิกหน้าต่างภาพก่อน): q/Esc = ปิด · s = บันทึกภาพ out\\view_<เวลา>.png · g = เปิด/ปิดเส้นตาราง

รันจาก A:\\Project\\Robotic-Arm-101:
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\view_cameras.py --gripper-cam 2 --top-cam 1
index ไม่ตายตัว — ดูภาพยืนยันว่าตัวไหนเห็นปากคีบ ตัวไหนเห็นโต๊ะ
"""

import argparse
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

WIDTH, HEIGHT, FPS = 640, 480, 30  # ตามสัญญาข้อมูล
STALE_S = 0.5
OUT_DIR = Path(__file__).resolve().parent / "out"
WINDOW = "cameras - q quit, s snapshot, g grid"


class Camera:
    """อ่านกล้องต่อเนื่องในเธรดแยก เก็บเฟรมล่าสุด + FPS"""

    def __init__(self, name: str, index: int):
        self.name, self.index = name, index
        self.frame = None
        self.frame_time = 0.0
        self.fps = 0.0
        self.error = ""
        self._stop = False
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def _run(self):
        cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, FPS)
        if not cap.isOpened():
            self.error = "OPEN FAILED"
            return
        count, t_window = 0, time.perf_counter()
        while not self._stop:
            ok, frame = cap.read()
            now = time.perf_counter()
            if not ok:
                self.error = "READ FAILED"
                time.sleep(0.05)
                continue
            self.error = ""
            with self._lock:
                self.frame, self.frame_time = frame, now
            count += 1
            if now - t_window >= 1.0:
                self.fps, count, t_window = count / (now - t_window), 0, now
        cap.release()

    def latest(self):
        with self._lock:
            return self.frame, self.frame_time

    def stop(self):
        self._stop = True
        self._thread.join(timeout=2)


def label(img, lines, color):
    for i, text in enumerate(lines):
        y = 28 + i * 28
        cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)


def draw_grid(img, step=80):
    h, w = img.shape[:2]
    for x in range(step, w, step):
        cv2.line(img, (x, 0), (x, h), (0, 255, 255), 1)
    for y in range(step, h, step):
        cv2.line(img, (0, y), (w, y), (0, 255, 255), 1)
    cv2.drawMarker(img, (w // 2, h // 2), (0, 0, 255), cv2.MARKER_CROSS, 30, 2)


def panel(cam: Camera, grid: bool):
    frame, t = cam.latest()
    if frame is None:
        img = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        label(img, [f"{cam.name} (index {cam.index})",
                    cam.error or "opening camera... (~10 s)"], (0, 0, 255))
        return img, None
    img = frame.copy()
    if img.shape[:2] != (HEIGHT, WIDTH):  # กล้องให้ขนาดอื่น → ย่อให้วางคู่กันได้ (แจ้งบนภาพ)
        size_note = f" got {img.shape[1]}x{img.shape[0]}"
        img = cv2.resize(img, (WIDTH, HEIGHT))
    else:
        size_note = ""
    if grid:
        draw_grid(img)
    age = time.perf_counter() - t
    stale = age > STALE_S or cam.error
    bright = float(frame.mean())
    lines = [f"{cam.name} (index {cam.index}){size_note}",
             f"{cam.fps:4.1f} fps  brightness {bright:3.0f}"]
    if stale:
        lines.append(f"STALE {age:.1f}s {cam.error}")
    elif bright < 40:
        lines.append("TOO DARK")
    label(img, lines, (0, 0, 255) if stale else (255, 255, 255))
    return img, frame


def main():
    p = argparse.ArgumentParser(description="ดูภาพสดกล้องสองตัวคู่กัน")
    p.add_argument("--gripper-cam", type=int, required=True, help="index กล้องบนแขน")
    p.add_argument("--top-cam", type=int, required=True, help="index กล้องด้านบน")
    p.add_argument("--seconds", type=float, default=0, help="ปิดเองหลังกี่วินาที (0 = จนกด q)")
    args = p.parse_args()
    if args.gripper_cam == args.top_cam:
        raise SystemExit("❌ --gripper-cam กับ --top-cam ต้องเป็นคนละตัว")

    cams = [Camera("gripper", args.gripper_cam).start(), Camera("top", args.top_cam).start()]
    grid = False
    start = time.perf_counter()
    try:
        while True:
            panels = [panel(c, grid) for c in cams]
            cv2.imshow(WINDOW, np.hstack([img for img, _ in panels]))
            key = cv2.waitKey(15) & 0xFF
            # คีย์บอร์ดไทยเกษมณี (หน้าต่าง OpenCV ส่งเป็นรหัส TIS-620): ๆ = 0xE6 (q), เ = 0xE0 (g), ห = 0xCB (s)
            if key in (ord("q"), ord("Q"), 0xE6, 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord("g"), ord("G"), 0xE0):
                grid = not grid
            if key in (ord("s"), ord("S"), 0xCB):
                OUT_DIR.mkdir(exist_ok=True)
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                for cam, (_, raw) in zip(cams, panels):
                    if raw is not None:  # บันทึกภาพดิบ (ไม่มีข้อความ/ตาราง)
                        path = OUT_DIR / f"view_{stamp}_{cam.name}.png"
                        cv2.imwrite(str(path), raw)
                        print(f"บันทึก {path}")
            if args.seconds and time.perf_counter() - start > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        for c in cams:
            print(f"{c.name} (index {c.index}): {c.fps:.1f} fps {c.error}")
            c.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
