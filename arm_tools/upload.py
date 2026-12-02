"""อัป dataset ขึ้น Hugging Face (private ใน org ของทีม) ด้วย LeRobot push_to_hub

ใช้ push_to_hub ของ LeRobot (ไม่ใช่ลากไฟล์ขึ้นเว็บ) เพราะมันติด tag เวอร์ชัน codebase ให้
→ B โหลดบน Colab ด้วย LeRobotDataset ได้ · ไม่ต่ออุปกรณ์ · ถามยืนยันก่อนอัปทุกครั้ง

รันจาก A:\\Project\\Robotic-Arm-101 (ต้อง `hf auth login` ก่อน):
    .\\.inspection\\reference-space\\.venv-hardware\\Scripts\\python.exe arm_tools\\upload.py --name so101_cube_to_box_v0
"""

import argparse
import json
from pathlib import Path

from huggingface_hub import HfApi

from record import DATASETS_DIR, HF_USER


def main() -> None:
    p = argparse.ArgumentParser(description="อัป dataset ขึ้น HF (private)")
    p.add_argument("--name", required=True, help="ชื่อ dataset ใน datasets\\")
    args = p.parse_args()

    root = DATASETS_DIR / args.name
    info_path = root / "meta" / "info.json"
    if not info_path.exists():
        raise SystemExit(f"❌ ไม่พบ dataset ที่ {root}")
    info = json.loads(info_path.read_text(encoding="utf-8"))
    repo_id = f"{HF_USER}/{args.name}"
    size_mb = sum(f.stat().st_size for f in root.rglob("*") if f.is_file()) / 1e6

    api = HfApi()
    who = api.whoami()
    orgs = [o["name"] for o in who.get("orgs", [])]
    if HF_USER not in orgs and who["name"] != HF_USER:
        raise SystemExit(f"❌ บัญชี {who['name']} ไม่ได้อยู่ใน {HF_USER} (orgs: {orgs})")

    print(f"บัญชี      : {who['name']}")
    print(f"repo id    : {repo_id}  (private)")
    print(f"จากโฟลเดอร์: {root}")
    print(f"ข้อมูล     : {info['total_episodes']} ep, {info['total_frames']} เฟรม, {info['fps']} fps, {size_mb:.0f} MB")
    notes = DATASETS_DIR / f"{args.name}_notes.csv"
    if notes.exists():
        print(f"notes (ไม่ได้อัป ส่งให้ B แยก): {notes}")
    if input("\nพิมพ์ yes เพื่ออัป: ").strip().lstrip("﻿").lower() != "yes":  # ตัด BOM จาก PowerShell pipe
        print("ยกเลิก ไม่ได้อัปอะไร")
        return

    from lerobot.datasets import LeRobotDataset  # import ช้า จึงโหลดหลังยืนยัน

    dataset = LeRobotDataset(repo_id, root=root)
    dataset.push_to_hub(private=True, tags=["so101", "lerobot", "imitation-learning"])

    # ตรวจผลบน HF
    repo = api.repo_info(repo_id, repo_type="dataset")
    refs = api.list_repo_refs(repo_id, repo_type="dataset")
    files = api.list_repo_files(repo_id, repo_type="dataset")
    print(f"\n✅ อัปแล้ว: https://huggingface.co/datasets/{repo_id}")
    print(f"   private={repo.private} · tags={[t.name for t in refs.tags]} · {len(files)} ไฟล์")


if __name__ == "__main__":
    main()
