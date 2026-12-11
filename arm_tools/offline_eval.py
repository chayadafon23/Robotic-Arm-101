"""ทดสอบโมเดลกับเฟรมที่อัดไว้ (ไม่ต่อแขน)

ป้อนเฟรมจาก dataset ให้โมเดล แล้วเทียบ action ที่ทำนายล่วงหน้ากับ action ที่อัดไว้จริง
เทียบกับ baseline "อยู่นิ่ง" (action = state ปัจจุบัน) และวัดเวลาต่อ chunk

ใช้ได้ทั้ง ACT และ SmolVLA (อ่านชนิดโมเดลจาก config.json)
ข้อจำกัด: ถ้าเป็น episode ที่ใช้เทรน ผลดีแปลว่า "จำข้อมูลได้" ไม่ได้แปลว่าใช้กับฉากจริงได้

ตัวอย่าง:
  python arm_tools\\offline_eval.py --model "<โฟลเดอร์ pretrained_model>"
  python arm_tools\\offline_eval.py --model "<...>" --episodes 0 35 69 --stride 15
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parent.parent


def main() -> None:
    p = argparse.ArgumentParser(description="ทดสอบโมเดลกับเฟรมที่อัดไว้ (ไม่ต่อแขน)")
    p.add_argument("--model", required=True, help="โฟลเดอร์ pretrained_model")
    p.add_argument("--name", default="so101_cube_to_box_v1", help="ชื่อ dataset ใน datasets\\")
    p.add_argument("--episodes", type=int, nargs="+", default=[5, 20, 30, 40, 55, 69])
    p.add_argument("--stride", type=int, default=25, help="ทดสอบทุกกี่เฟรม")
    p.add_argument("--device", default="cuda")
    args = p.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    cfg = PreTrainedConfig.from_pretrained(args.model)
    ds = LeRobotDataset(f"so101-little-team/{args.name}", root=ROOT / "datasets" / args.name)
    ep = np.array([int(x) for x in ds.hf_dataset["episode_index"]])
    act = np.stack([np.asarray(a) for a in ds.hf_dataset["action"]])

    t = time.time()
    pol = get_policy_class(cfg.type).from_pretrained(args.model).to(args.device).eval()
    pre, post = make_pre_post_processors(pol.config, pretrained_path=args.model)
    print(f"โมเดล {cfg.type} · chunk {cfg.chunk_size} · โหลด {time.time() - t:.1f} วิ")

    chunk = cfg.chunk_size
    horizons = [h for h in (0, 15, 30, 60, 90) if h < chunk] + [chunk - 1]
    horizons = sorted(set(horizons))
    times, all_m, all_s = [], [], []
    print("คลาดเฉลี่ย (องศา) ที่ทำนายล่วงหน้า +N เฟรม · model = โมเดล, stay = อยู่นิ่ง")
    for e in args.episodes:
        idx = np.where(ep == e)[0]
        if len(idx) <= max(horizons):
            print(f"ep {e}: ไม่มีหรือสั้นเกิน ข้าม")
            continue
        em = {h: [] for h in horizons}
        es = {h: [] for h in horizons}
        for i in idx[: -max(horizons)][:: args.stride]:
            fr = ds[int(i)]
            obs = {k: v for k, v in fr.items() if k.startswith("observation.")}
            obs["task"] = fr["task"]
            with torch.inference_mode():
                if args.device == "cuda":
                    torch.cuda.synchronize()
                t = time.time()
                ch = pol.predict_action_chunk(pre(obs))
                if args.device == "cuda":
                    torch.cuda.synchronize()
                times.append(time.time() - t)
                ch = post(ch[0]).float().cpu().numpy()
            st = fr["observation.state"].numpy()
            for h in horizons:
                em[h].append(np.abs(ch[h] - act[i + h]).mean())
                es[h].append(np.abs(st - act[i + h]).mean())
        all_m.append([np.mean(em[h]) for h in horizons])
        all_s.append([np.mean(es[h]) for h in horizons])
        print(f"ep {e:3d} " + " | ".join(f"+{h} model {np.mean(em[h]):4.1f} stay {np.mean(es[h]):4.1f}" for h in horizons))
    if all_m:
        m, s = np.mean(all_m, 0), np.mean(all_s, 0)
        print("เฉลี่ย  " + " | ".join(f"+{h} model {a:4.1f} stay {b:4.1f}" for h, a, b in zip(horizons, m, s)))
    if len(times) > 2:
        tt = np.array(times[2:]) * 1000
        print(f"เวลาต่อ chunk: กลาง {np.median(tt):.0f} ms · สูงสุด {tt.max():.0f} ms "
              f"(chunk {chunk} เฟรม = {chunk / 30 * 1000:.0f} ms ที่ 30 fps)")
    if args.device == "cuda":
        print(f"VRAM สูงสุด {torch.cuda.max_memory_allocated() / 1e9:.2f} GB")


if __name__ == "__main__":
    main()
