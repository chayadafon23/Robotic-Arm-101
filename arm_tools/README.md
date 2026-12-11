# arm_tools — เครื่องมือ IL ฝั่ง A (เขียนใหม่ 2026-11-29)

เครื่องมือเก็บ dataset / วัดผล งานหยิบลูกบาศก์ใส่กล่อง (SO-101, LeRobot 0.7.0)

- เขียนใหม่ทีละตัว ไม่อิง `A:\SO-arm` อีกต่อไป
- ใช้ตัวบันทึก dataset ของ LeRobot (`lerobot[dataset]==0.7.0`) เพื่อให้ B เปิดบน Colab ได้
- `il_tools\` เดิมเก็บไว้อ้างอิงเท่านั้น
- Python: `.inspection\reference-space\.venv-hardware\Scripts\python.exe` · รันจาก `A:\Project\Robotic-Arm-101`

## เครื่องมือ (ลำดับที่จะเขียน)

| # | ไฟล์ | ทำอะไร | แขนขยับ | สถานะ |
| --- | --- | --- | --- | --- |
| 1 | `check_cameras.py` | เช็กกล้อง index 1, 2 ทีละตัว (640×480 @30, DSHOW) วัด FPS/ความสว่าง บันทึกภาพ `out\cam_<i>.png` | ไม่ | ✅ ผ่านกับกล้องจริง 2026-11-29 (1 = top, 2 = gripper) |
| 1b | `view_cameras.py` | ดูภาพสดสองกล้องคู่กัน (`--gripper-cam --top-cam`) เธรดแยกต่อกล้อง · แสดง fps/ความสว่าง/STALE · s = บันทึกภาพ `out\view_*.png` · g = เส้นตาราง · q = ปิด · เปิดกล้องใช้ ~10 วิ | ไม่ | ✅ ทดสอบ 2026-12-02 (gripper 27.8 / top 26.0 fps) |
| 2 | (ใช้ `teleop.py --watch` แทน) | อ่านมุมแขน + เช็ก calibration | ไม่ | ✅ ครอบคลุมโดย `--watch` |
| 3 | `teleop.py` | `--watch` = เช็ก calibration + ดูมุม leader/follower (ไม่ขยับ) · ปกติ = teleop: Enter → follower sync ไปหาท่า leader เอง (1.5°/รอบ ≈45°/วิ, timeout 20 วิ) แล้วตามปกติ · ตั้ง goal ก่อนเปิด torque · ไม่จำกัดก้าว/wrist_roll ตามที่ผู้ใช้เลือก · `connect_and_sync()` ใช้ร่วมกับ record.py | ขยับ (โหมดปกติ) | ✅ ใช้ได้กับแขนจริง 2026-11-29 (หลัง calibrate leader ใหม่) · sync ใช้ได้ |
| 4 | `record.py` | อัด dataset: sync follower → leader → รอ Enter → นับถอยหลัง 5 วิ → อัด 15 วิ · ปุ่ม Enter/r/q · ภาพสด 2 กล้อง + Hz · repo id `so101-little-team/<name>` ไม่เติมวันเวลา · notes `datasets\<name>_notes.csv` (`--scene`) · `--resume` | ขยับ | ✅ ใช้ได้กับแขนจริง 2026-11-29 (`test_record` 2 ep @29.7 Hz, ปุ่ม R ผ่าน) · รับปุ่มไทย/อังกฤษ · v1 ครบ 70 ep 2026-12-01 · โหมดหลายสี `--targets red,yellow,blue` / `--task` ✅ ใช้กับแขนจริงแล้ว (pilot v2 12 ep 2026-12-08) · `--shuffle-layout` สุ่มช่องวางลูกบาศก์ 4 สี (TL/TR/BL/BR ตามภาพ top) ทุก ep แสดงผังมุมขวาล่าง ปุ่ม l = สุ่มใหม่ · notes คอลัมน์ `layout` · ✅ ใช้กับแขนจริงแล้ว: อัด `so101_color_pick_v2` ครบ 280 ep (สีละ 70, สีเป้าแต่ละสีอยู่แต่ละช่อง 17–18 ครั้ง) 2026-12-08 ถึง 2026-12-10 |
| 5 | `qc.py` | QC dataset (อ่านไฟล์อย่างเดียว): เฟรม/Hz/ฉาก, เฟรมดำ/ค้าง/ซ้ำ%, แขนไม่ขยับ, gripper ไม่เปิด-ปิด, มุมกระโดด + contact sheet `out\qc_<name>_pN.png` (20 ep/หน้า) | ไม่ | ✅ รันกับ `test_record`, `test_record2` แล้ว |
| 5a | `check_layout.py` | ตรวจ dataset ที่อัดด้วย `--shuffle-layout` จากภาพ top (อ่านไฟล์อย่างเดียว): เฟรมแรก ลูกบาศก์อยู่ช่องตรงกับ `layout` ใน notes ไหม · เฟรมท้าย ลูกสีเป้าลงกล่องแล้วไหม · หาสีด้วย HSV · ผล ✅ / ❌ ผังไม่ตรง / ⚠️ ตรวจไม่ได้ (ลูกชิดกล่องหรือแขนบัง → เปิดภาพ `out\layout_<name>_pN.png` ดูเอง) · `--start N` ตรวจเฉพาะ ep ที่อัดเพิ่ม | ไม่ | ✅ ย้ายเข้ามา 2026-12-11 · v2 280 ep: ✅ 191 · ❌ 0 · ⚠️ 89 (ดูภาพแล้วถูกทั้งหมด) · ค่า HSV ตั้งตามฉาก v2 |
| 5b | `upload.py` | อัป dataset ขึ้น HF `so101-little-team/<name>` แบบ private ด้วย `push_to_hub` ของ LeRobot (ติด tag เวอร์ชัน) · แสดงสรุป + ถามพิมพ์ yes ก่อนอัป · ตรวจผลบน HF หลังอัป | ไม่ | ✅ อัป v0 แล้ว 2026-11-30 (private, tag v3.0, ดาวน์โหลดกลับได้) |
| 5c | `offline_eval.py` | ทดสอบโมเดล ACT/SmolVLA กับเฟรมที่อัดไว้ (ไม่ต่อแขน): ป้อนเฟรมจาก dataset เทียบ action ที่ทำนายล่วงหน้า (+0 ถึง +chunk เฟรม) กับ action จริง และกับ baseline "อยู่นิ่ง" · วัดเวลาต่อ chunk + VRAM · `--model --name --episodes --stride --device` · ผลดีกับ ep ที่ใช้เทรน = จำข้อมูลได้ ไม่ได้แปลว่าใช้กับฉากจริงได้ | ไม่ | ✅ ACT 40k 2026-12-11 (v1 ep 5, 40: +30 เฟรม คลาด 2.7° เทียบอยู่นิ่ง 13.5° · 157 ms/chunk) · ✅ SmolVLA 45k 2026-12-11 หลังซ่อม `transformers` ใน venv (v1 ep 5, 40: +30 เฟรม คลาด 1.6° เทียบอยู่นิ่ง 11.9° · 2.2 วิ/chunk) |
| 6 | | วัดผล P1–P10 | ขยับ | ยังไม่เริ่ม |
| ทีหลัง | | เว็บรันโปรแกรม + ฟังก์ชันกำหนดกล้อง (index → `gripper`/`top`) | — | ยังไม่เริ่ม |

**กติกากล้อง:** index ไม่ตายตัว (ล่าสุด 1 = `top`, 2 = `gripper`) — ห้ามใส่ index ตายตัวในโค้ด รับจากตัวเลือก/การตั้งค่าเสมอ
