#!/usr/bin/env python3
"""T-0005 AC 自检：结构化日志 + rosbag + 轨迹一致性 + 落盘口径。

用法：
  python3 scripts/t0005_check.py --csv <ws>/logs/run_*.csv \
      --traj <ws>/logs/t0005_traj_*.json --baginfo <ws>/logs/t0005_baginfo_*.txt --ws <ws>

判定（卡片 AC 草案）：
  AC-1  rosbag 话题 = 冻结清单（§1 中已实现的话题，不含 /tf、/tf_static），时长与运行一致
  AC-2  结构化日志 ≥10 Hz（state 行），表头 = INTERFACES §5 冻结字段，必填字段无空值
  AC-3  RViz Path（/trajectory 末点）与日志抽 3 点比对，位置误差 ≤0.05 m
  AC-4  bags/、logs/ 在 <ws>/ 下、在 src/ 之外，文件内无密钥
"""
import argparse
import csv
import json
import math
import os
import re
import sys

HEADER = ["timestamp", "record_type", "frame_id", "robot_x", "robot_y", "yaw",
          "linear_vel", "angular_vel",
          "notice_id", "notice_text", "confidence", "notice_status",
          "notice_x", "notice_y", "notice_z",
          "aligned_rgb_depth_dt_ms"]

# §1 中"已实现"的话题（T-0003 取消，/recognition/notice_results 不作录制项；/tf、/tf_static 未冻结，
# 本轮按 D-053 不录，避免把 CLI 私有 TF 混进记录）
BAG_TOPICS = [
    "/scan", "/camera/color/image_raw", "/camera/color/camera_info",
    "/camera/depth/image_raw", "/camera/depth/points",
    "/odom", "/perception/notice_detections", "/perception/debug_image", "/cmd_vel",
]

SECRET_RE = re.compile(r"(password|passwd|token|api[_-]?key|secret|BEGIN [A-Z ]*PRIVATE KEY)",
                       re.IGNORECASE)


def check_bag(path, out):
    if not os.path.isfile(path):
        out.append(("AC-1", False, "baginfo 缺失：%s" % path))
        return
    text = open(path, encoding="utf-8", errors="replace").read()
    m = re.search(r"Files:\s+(\d+)", text)
    dur = re.search(r"Duration:\s+([\d.]+)s", text)
    msgs = re.search(r"Messages:\s+(\d+)", text)
    topics = re.findall(r"Topic:\s+(/\S+)", text)
    missing = [t for t in BAG_TOPICS if t not in topics]
    extra = [t for t in topics if t not in BAG_TOPICS]
    ok = not missing and not extra and dur is not None and float(dur.group(1)) > 0
    out.append(("AC-1", bool(ok),
                "话题 %d 个（缺 %s / 多 %s），时长 %s s，消息 %s 条"
                % (len(topics), missing or "无", extra or "无",
                   dur.group(1) if dur else "?", msgs.group(1) if msgs else "?")))


def load_csv(path, out):
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        header = reader.fieldnames or []
        ok_h = header == HEADER
        out.append(("AC-2 表头", ok_h,
                    "表头%s INTERFACES §5 冻结字段" % ("符合" if ok_h else "不符合")))
        for r in reader:
            rows.append(r)
    return rows


def check_rows(rows, out):
    state = [r for r in rows if r.get("record_type") == "state"]
    empty_required = 0
    bad_frame = 0
    for r in state:
        for k in ("timestamp", "frame_id", "robot_x", "robot_y", "yaw",
                  "linear_vel", "angular_vel"):
            if r.get(k, "") == "":
                empty_required += 1
                break
        if r.get("frame_id") != "map":
            bad_frame += 1
    ok = (not empty_required and not bad_frame and len(state) >= 2)
    out.append(("AC-2 字段", ok,
                "state 行 %d 条；必填空缺 %d 条；frame_id≠map %d 条"
                % (len(state), empty_required, bad_frame)))
    if len(state) >= 2:
        t0 = float(state[0]["timestamp"])
        t1 = float(state[-1]["timestamp"])
        rate = (len(state) - 1) / (t1 - t0) if t1 > t0 else 0.0
        ok_rate = rate >= 9.5
        out.append(("AC-2 频率", ok_rate, "state 频率 %.2f Hz（≥10，允许 5%% 抖动）" % rate))


def check_traj(rows, traj_path, out):
    data = json.load(open(traj_path, encoding="utf-8"))
    samples = data.get("samples", [])
    errs = []
    for s in samples:
        best = None
        for r in rows:
            if r.get("record_type") != "state":
                continue
            dt = abs(float(r["timestamp"]) - s["traj_stamp"])
            if best is None or dt < best[0]:
                best = (dt, r)
        if best is None:
            errs.append(None)
            continue
        dt, r = best
        e = math.hypot(float(r["robot_x"]) - s["x"], float(r["robot_y"]) - s["y"])
        errs.append((round(dt, 3), round(e, 4)))
    ok = (len(samples) == 3 and all(x is not None and x[1] <= 0.05 and x[0] <= 0.20
                                    for x in errs))
    out.append(("AC-3", ok,
                "3 点比对（日志最近行 Δt / 位置误差 m）：%s" % errs))
    out.append(("AC-3 Path 长度", len(samples) == 3,
                "样本数 %d（RViz /trajectory 末点）" % len(samples)))


def check_paths(csv_path, bag_dir, ws, out):
    real_ws = os.path.realpath(ws)
    ok_dir = (os.path.realpath(csv_path).startswith(os.path.join(real_ws, "logs")) and
              os.path.realpath(bag_dir).startswith(os.path.join(real_ws, "bags")))
    out.append(("AC-4 目录", ok_dir,
                "日志 %s；bag %s；ws 根 %s" % (csv_path, bag_dir, real_ws)))
    hits = []
    for p in [csv_path]:
        for ln, line in enumerate(open(p, encoding="utf-8", errors="replace"), 1):
            if SECRET_RE.search(line):
                hits.append("%s:%d" % (os.path.basename(p), ln))
    for root, _, files in os.walk(bag_dir):
        for name in files:
            if name.endswith((".yaml", ".txt", ".json", ".csv")):
                p = os.path.join(root, name)
                txt = open(p, encoding="utf-8", errors="replace").read()
                if SECRET_RE.search(txt):
                    hits.append(os.path.relpath(p, bag_dir))
    out.append(("AC-4 无密钥", not hits, "命中 %s" % (hits or "无")))
    ok_src = "/src/" not in csv_path and "/src/" not in bag_dir
    out.append(("AC-4 不入 src", ok_src, "记录不在源码包内"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--traj", required=True)
    ap.add_argument("--baginfo", required=True)
    ap.add_argument("--bagdir", default="")
    ap.add_argument("--ws", required=True)
    args = ap.parse_args()

    out = []
    check_bag(args.baginfo, out)
    rows = load_csv(args.csv, out)
    check_rows(rows, out)
    check_traj(rows, args.traj, out)
    bag_dir = args.bagdir or os.path.dirname(os.path.dirname(args.baginfo))
    check_paths(args.csv, bag_dir, args.ws, out)

    print("=" * 78)
    for name, ok, detail in out:
        print("%-14s %s  %s" % (name, "PASS" if ok else "FAIL", detail))
    print("=" * 78)
    all_ok = all(ok for _, ok, _ in out)
    print("T-0005 自检总判定：%s" % ("PASS" if all_ok else "FAIL"))
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
