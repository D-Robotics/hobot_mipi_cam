#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""分析链 CLI：[EVAL] 日志 + recorder CSV（按 topic 分文件）+ 时钟旁车
-> 基线模式报告 + 指标 JSON。

用法：
  # 推荐：运行目录（自动发现 recorder_<topic>.csv、recorder.csv.clock、meta.txt、
  #       bw_*.txt / res_samples.csv；旧版混写 recorder.csv 自动回退兼容）
  python3 analyze.py --run-dir <运行目录> \
      [--log <driver.log>] [--image-domain mono|realtime] \
      [--out-md report.md] [--out-json metrics.json]

  # 单文件（旧版混写文件或单个 topic 文件；时钟旁车取 <csv>.clock）
  python3 analyze.py --csv <recorder.csv> --log <driver.log> ...
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from parsers import (clock_sidecar_path, collect_recorder_csvs,
                     load_recorder_csvs, parse_clock_sidecar, parse_eval_log)
from metrics import analyze as run_analyze, expected_from_launch_args
from report import render_baseline_report


def main():
    ap = argparse.ArgumentParser(description="mipi_cam 评测分析链（基线模式）")
    ap.add_argument("--run-dir", default=None,
                    help="运行目录：自动发现按 topic 分文件的 recorder_*.csv"
                         "（旧版 recorder.csv 回退）、共享 .clock 与 meta.txt")
    ap.add_argument("--csv", default=None,
                    help="单个 recorder CSV 路径（与 --run-dir 二选一）")
    ap.add_argument("--log", default=None, help="驱动日志（含 [EVAL] 行）路径")
    ap.add_argument("--image-domain", choices=["auto", "mono", "realtime"], default="auto",
                    help="图像 stamp 时钟域（auto=按 stamp 量级自动识别；"
                         "frame_ts_type=sensor→mono，realtime→realtime）")
    ap.add_argument("--out-md", default=None, help="输出 Markdown 报告路径")
    ap.add_argument("--out-json", default=None, help="输出指标 JSON 路径")
    ap.add_argument("--meta", default=None,
                    help="运行目录 meta.txt；默认取 --run-dir 或 CSV 同目录的 meta.txt")
    args = ap.parse_args()

    if not args.run_dir and not args.csv:
        ap.error("需要 --run-dir 或 --csv")
    if args.run_dir and args.csv:
        ap.error("--run-dir 与 --csv 二选一")

    if args.log is not None and not os.path.exists(args.log):
        print(f"error: --log 文件不存在：{args.log}", file=sys.stderr)
        sys.exit(2)

    if args.run_dir:
        run_dir = os.path.abspath(args.run_dir)
        if not os.path.isdir(run_dir):
            print(f"error: --run-dir 不是目录：{run_dir}", file=sys.stderr)
            sys.exit(2)
        csv_paths = collect_recorder_csvs(run_dir)
        if not csv_paths:
            print(f"error: 目录内无 recorder_*.csv / recorder.csv：{run_dir}",
                  file=sys.stderr)
            sys.exit(2)
        # 共享时钟旁车在 run 目录（recorder.csv.clock）
        clock_candidates = [clock_sidecar_path(run_dir)]
        default_meta = os.path.join(run_dir, "meta.txt")
    else:
        csv_paths = [args.csv]
        if not os.path.exists(csv_paths[0]):
            print(f"error: --csv 文件不存在：{csv_paths[0]}", file=sys.stderr)
            sys.exit(2)
        csv_dir = os.path.dirname(os.path.abspath(csv_paths[0]))
        # 单文件模式：<csv>.clock，找不到回退同目录共享旁车（传入单个 topic 文件时）
        clock_candidates = [csv_paths[0] + ".clock", clock_sidecar_path(csv_dir)]
        default_meta = os.path.join(csv_dir, "meta.txt")

    rows, skipped, csv_files = load_recorder_csvs(csv_paths)
    aux_dir = os.path.dirname(os.path.abspath(csv_paths[0]))
    meta_path = args.meta or default_meta

    eval_text = ""
    if args.log:
        log_path = args.log
    elif args.run_dir:
        # 仅 --run-dir 模式自动发现默认日志（--csv 模式保持旧行为：不给不读）
        log_path = os.path.join(run_dir, "mipi_cam.eval.log")
        if not os.path.exists(log_path):
            log_path = None
    else:
        log_path = None
    if log_path:
        with open(log_path, "r", encoding="utf-8", errors="replace") as f:
            eval_text = f.read()

    offset = 0
    for clock_path in clock_candidates:
        if os.path.exists(clock_path):
            with open(clock_path, "r", encoding="utf-8") as f:
                off = parse_clock_sidecar(f.read())
                offset = off if off is not None else 0
            break
    expected = None
    expected_topics = None
    thresholds = None  # meta.txt 缺失时保持 None（原先此处会 UnboundLocalError）
    if os.path.exists(meta_path):
        with open(meta_path, "r", encoding="utf-8", errors="replace") as f:
            meta_text = f.read()
        expected = expected_from_launch_args(meta_text)
        image_topics = info_topics = None
        for line in meta_text.splitlines():
            if line.startswith("image_topics="):
                try:
                    image_topics = json.loads(line.split("=", 1)[1])
                except ValueError:
                    pass
            elif line.startswith("info_topics="):
                try:
                    info_topics = json.loads(line.split("=", 1)[1])
                except ValueError:
                    pass
            elif line.startswith("thresholds="):
                try:
                    thresholds = json.loads(line.split("=", 1)[1])
                except ValueError:
                    pass
        expected_topics = (image_topics or []) + (info_topics or []) or None

    result = run_analyze(rows, eval_text,
                         image_domain=None if args.image_domain == "auto" else args.image_domain,
                         clock_offset_ns=offset,
                         expected=expected,
                         expected_topics=expected_topics,
                         thresholds=thresholds)

    # 17-bandwidth / 19-resources：run 目录附加文件（bw_*.txt / res_samples.csv）
    bw_dir = aux_dir
    bw_files = {}
    res_text = None
    if os.path.isdir(bw_dir):
        for name in os.listdir(bw_dir):
            try:
                if name.startswith("bw_") and name.endswith(".txt"):
                    safe = name[3:-4]              # _image_left_raw
                    if safe.startswith("_"):
                        topic = safe.replace("_", "/", 1)   # /image_left_raw
                        with open(os.path.join(bw_dir, name), encoding="utf-8",
                                  errors="replace") as f:
                            bw_files[topic] = f.read()
                elif name == "res_samples.csv":
                    with open(os.path.join(bw_dir, name), encoding="utf-8",
                              errors="replace") as f:
                        res_text = f.read()
            except OSError:
                pass

    rerun = False
    if bw_files or res_text is not None:
        from metrics import _RES_CSV, set_bw_files
        set_bw_files(bw_files)
        if res_text is not None:
            _RES_CSV["res_samples.csv"] = res_text
        rerun = True
    if rerun:
        result = run_analyze(rows, eval_text,
                             image_domain=None if args.image_domain == "auto" else args.image_domain,
                             clock_offset_ns=offset,
                             expected=expected,
                             expected_topics=expected_topics,
                             thresholds=thresholds)
    result["meta"]["csv_skipped_rows"] = skipped
    result["meta"]["csv_files"] = {
        os.path.basename(f["path"]): f["rows"] for f in csv_files}
    result["meta"]["expected_source"] = meta_path if expected else None
    result["meta"]["expected_topics"] = expected_topics

    md = render_baseline_report(result)
    if args.out_md:
        with open(args.out_md, "w", encoding="utf-8") as f:
            f.write(md)
        print(f"report  -> {args.out_md}")
    if args.out_json:
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        print(f"metrics -> {args.out_json}")
    if not args.out_md and not args.out_json:
        print(md)


if __name__ == "__main__":
    main()
