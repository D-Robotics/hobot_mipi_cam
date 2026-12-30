#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cam-IMU 时间戳差绘图：每帧图像 t0 与最近 IMU 样本的带符号偏差 → PNG。

口径与 metrics.cam_imu_metrics / cam_imu_drift_metrics 一致（13/14 轮），
并按量级自适应 IMU 戳域（S100 event 后端=mono 不减 offset；I2C 后端/X5
=realtime 减 .clock 旁车 offset → mono）：
- IMU：recorder CSV imu 行，域判别后归一到 mono；
- 帧 t0（source=exposure，优先）：exposure 事件 trig + exp/2 − 硬件域偏移中位
  （走 _exposure_gate 可信闸门，同 13 轮 D-02/D-03）；
- 帧 t0（source=stamp，回退）：CSV 图像 stamp 按域归一（frame_ts_type=sensor→mono，
  realtime→减 offset）。无 exposure 埋点的运行（如 S100 默认配置）用这条路径；
  含帧读出延迟，绝对值偏大，看趋势/跳变仍有意义。

面板 1：偏差散点 + 分桶均值 + 线性拟合（漂移），标跳变窗口与 ±T/2 相位包络；
面板 2：偏差直方图（相位随机时近似均匀）。

--mode latency：IMU 与 image 分面板绘图（不对差）。两流 stamp 先按量级判域
归一到同一 mono 时间轴（对齐基准=全流最早 mono 戳），画「接收时刻 − 数据
时间戳」延时（ms）随时间曲线——即接收链路延时（含驱动/序列化/DDS 传输），
附顶部覆盖 rug（两流采样覆盖与缺口一目了然）。图像按 topic 分面板
（--topic 过滤），IMU 单面板。

用法：
  python3 eval/tools/analyze/plot_cam_imu_ts.py --run-dir eval/logs/C16_xxx/ \
      [--mode diff|latency] [--out <png>] [--source auto|exposure|stamp] \
      [--topic /image_left_raw] [--bucket-s 60] [--imu-hz 200]
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from parsers import (clock_sidecar_path, collect_recorder_csvs,  # noqa: E402
                     load_recorder_csvs, parse_clock_sidecar, parse_eval_log)
from metrics import (_domain_of, _exposure_gate, _i2, detect_image_domain,  # noqa: E402
                     percentile)

IMU_HZ_DEFAULT = 200.0


def _frame_t0_from_exposure(eval_events):
    """exposure 事件 → [(mono, t0_mono_ns)]；同 13 轮：trig + exp/2 − hw 偏移中位。"""
    from collections import defaultdict
    groups = defaultdict(list)
    for e in eval_events:
        if e["event"] == "exposure":
            kv = e["kv"]
            groups[(_i2(kv, "pipe"), str(kv.get("stream")))].append((e["ts_mono"], kv))
    out = []
    for items in groups.values():
        offs = sorted(hw - mono for mono, kv in items
                      for hw in [_i2(kv, "ts_hw_ns")] if hw and hw > 0)
        if not offs:
            continue
        off = percentile(offs, 50)
        mono_by_ts = {}
        for mono, kv in items:
            ts = _i2(kv, "ts_frame")
            if ts is not None and ts not in mono_by_ts:
                mono_by_ts[ts] = mono
        trig = {}
        for _, kv in items:
            ts, tg = _i2(kv, "ts_frame"), _i2(kv, "ts_trig_ns")
            if ts is not None and tg is not None:
                trig[ts] = tg
        for ts, exp in _exposure_gate([kv for _, kv in items])["usable"]:
            if ts in trig:
                out.append((mono_by_ts.get(ts, ts), trig[ts] + exp * 1000 // 2 - off))
    out.sort()
    return out


def _frame_t0_from_stamps(rows, clock_offset_ns, image_domain=None, topic=None):
    """CSV 图像 stamp → [(stamp_mono, stamp_mono)]；同 stamp 多 topic 去重。"""
    domain = image_domain or detect_image_domain(rows)
    stamps = {r.stamp_ns if domain == "mono" else r.stamp_ns - clock_offset_ns
              for r in rows
              if r.encoding not in ("imu", "camera_info")
              and (topic is None or r.topic == topic)}
    return [(s, s) for s in sorted(stamps)]


def collect_diff_points(rows, eval_events, clock_offset_ns=0,
                        source="auto", topic=None, image_domain=None,
                        imu_hz=None):
    """→ {'source','points','frames','imu_count','image_domain','imu_period_us',
    'imu_domain','skipped_unpaired'}。

    points: [(t_s 自首帧起, diff_us=最近 IMU − 帧 t0)]，按 t_s 升序；
    skipped_unpaired：最近邻距离 > 2×IMU 周期的帧（覆盖缺口/停采），已剔除；
    无 IMU 或无帧返回 None。imu_period_us 取 IMU 样本间隔中位（实测），
    不足 2 个样本回退标称频率（默认 200Hz）。

    IMU 戳域随后端变（S100 event 后端=mono，I2C 后端/X5=realtime）：
    按量级判域（同 metrics._domain_of），仅 realtime 减 .clock offset 归一。
    """
    import bisect
    imu_raw = [r.stamp_ns for r in rows if r.encoding == "imu"]
    if not imu_raw:
        return None
    imu_domain = _domain_of(imu_raw)
    imu_mono = sorted(s - clock_offset_ns if imu_domain == "realtime" else s
                      for s in imu_raw)
    itv = sorted(b - a for a, b in zip(imu_mono, imu_mono[1:]) if b > a)
    period_us = ((percentile(itv, 50) / 1000.0) if itv
                 else 1e6 / float(imu_hz or IMU_HZ_DEFAULT))
    frames = []
    used = None
    if source in ("auto", "exposure"):
        frames = _frame_t0_from_exposure(eval_events)
        if frames:
            used = "exposure"
        elif source == "exposure":
            return None
    if not frames:
        frames = _frame_t0_from_stamps(rows, clock_offset_ns, image_domain, topic)
        used = "stamp"
    if not frames:
        return None

    # 配对距离闸门：|diff| > 2×IMU 周期不是相位（IMU 覆盖缺口/停采），
    # 剔除并计数（启动段图像常早于 IMU 首样 0.x s，不剔会压扁 y 轴）
    max_pair_us = 2.0 * period_us
    t0 = frames[0][0]
    points = []
    skipped = 0
    for mono, tv in frames:
        i = bisect.bisect_left(imu_mono, tv)
        cands = [imu_mono[j] for j in (i - 1, i) if 0 <= j < len(imu_mono)]
        if not cands:
            skipped += 1
            continue
        nearest = min(cands, key=lambda x: abs(x - tv))
        diff_us = (nearest - tv) / 1000.0
        if abs(diff_us) > max_pair_us:
            skipped += 1
            continue
        points.append(((mono - t0) / 1e9, diff_us))

    return {"source": used, "points": points, "frames": len(frames),
            "imu_count": len(imu_mono), "image_domain": image_domain,
            "imu_domain": imu_domain, "imu_period_us": period_us,
            "skipped_unpaired": skipped}


def collect_latency_series(rows, clock_offset_ns=0, topic=None):
    """按流收集「接收时刻 − 数据时间戳」延迟（ms），两流归一到同一 mono 轴。

    → {'t0_ns': 对齐基准（全流最早 mono 戳）, 'image_domain', 'imu_domain',
       'series': [{'name','kind':'image'|'imu','points':[(t_s,lat_ms)],
                   'stats':{'n','mean_ms','p50_ms','p95_ms','p99_ms','max_ms'}}]}
    图像按 topic 分流（camera_info 不计；--topic 过滤）；IMU 单流。
    延时口径 = recorder 接收时刻 − stamp（mono 归一后），即接收链路延时。
    """
    from collections import defaultdict
    img_rows = [r for r in rows
                if r.encoding not in ("imu", "camera_info")
                and (topic is None or r.topic == topic)]
    imu_rows = [r for r in rows if r.encoding == "imu"]
    if not img_rows and not imu_rows:
        return None
    img_domain = detect_image_domain(rows)
    imu_domain = (_domain_of([r.stamp_ns for r in imu_rows])
                  if imu_rows else None)

    def _norm(stamp, domain):
        return stamp - clock_offset_ns if domain == "realtime" else stamp

    by_topic = defaultdict(list)
    for r in img_rows:
        by_topic[r.topic].append((_norm(r.stamp_ns, img_domain), r.recv_mono_ns))
    streams = [(t, "image", pts) for t, pts in sorted(by_topic.items())]
    if imu_rows:
        streams.append(("/imu_data", "imu",
                        [(_norm(r.stamp_ns, imu_domain), r.recv_mono_ns)
                         for r in imu_rows]))
    t0 = min(s for _, _, pts in streams for s, _ in pts)

    series = []
    for name, kind, pts in streams:
        pts.sort()
        lats = sorted((recv - s) / 1e6 for s, recv in pts)
        series.append({
            "name": name, "kind": kind,
            "points": [((s - t0) / 1e9, (recv - s) / 1e6) for s, recv in pts],
            "stats": {
                "n": len(lats),
                "mean_ms": round(sum(lats) / len(lats), 3),
                "p50_ms": round(percentile(lats, 50), 3),
                "p95_ms": round(percentile(lats, 95), 3),
                "p99_ms": round(percentile(lats, 99), 3),
                "max_ms": round(lats[-1], 3),
            },
        })
    return {"t0_ns": t0, "image_domain": img_domain, "imu_domain": imu_domain,
            "series": series}


def diff_stats(points, bucket_s=60.0, period_us=5000.0):
    """分桶均值 / 线性拟合斜率 / 跳变窗口（同 14 轮 D-03 判据）。"""
    if not points:
        return None

    def _fit(pts):
        n = len(pts)
        sx = sum(p[0] for p in pts)
        sy = sum(p[1] for p in pts)
        sxx = sum(p[0] * p[0] for p in pts)
        sxy = sum(p[0] * p[1] for p in pts)
        d = n * sxx - sx * sx
        if d == 0:
            return 0.0, 0.0
        slope = (n * sxy - sx * sy) / d
        return slope * 60.0, sy / n   # µs/min, 截距均值

    nb = max(1, int((points[-1][0] - points[0][0]) / bucket_s) + 1)
    buckets = [[] for _ in range(nb)]
    for sec, du in points:
        buckets[min(nb - 1, int(sec / bucket_s))].append(du)
    bstats = [{"t_s": i * bucket_s, "n": len(v),
               "mean_us": round(sum(v) / len(v), 1)}
              for i, v in enumerate(buckets) if v]
    jumps = []
    for a, b in zip(bstats, bstats[1:]):
        if abs(b["mean_us"] - a["mean_us"]) > 2 * period_us:
            jumps.append({"after_s": b["t_s"],
                          "delta_us": round(b["mean_us"] - a["mean_us"], 1)})
    clean = points
    if jumps:
        jt = {j["after_s"] for j in jumps}
        clean = [(s, d) for s, d in points
                 if int(s / bucket_s) * bucket_s not in jt]
    slope_clean, intercept = _fit(clean)
    diffs = sorted(abs(d) for _, d in points)
    return {
        "points": len(points),
        "span_min": round((points[-1][0] - points[0][0]) / 60.0, 2),
        "bucket_s": bucket_s,
        "buckets": bstats,
        "slope_us_per_min": round(slope_clean, 4),
        "slope_total_us": round(slope_clean * (points[-1][0] - points[0][0]) / 60.0, 1),
        "fit_intercept_us": round(intercept, 1),
        "jumps": jumps,
        "abs_p50_us": round(percentile(diffs, 50), 1) if diffs else None,
        "abs_p99_us": round(percentile(diffs, 99), 1) if diffs else None,
    }


def _run_latency_mode(rows, clock_offset_ns, args, out_path):
    """IMU 与 image 分面板：对齐时间轴上的「接收时刻 − 数据时间戳」延时图。"""
    data = collect_latency_series(rows, clock_offset_ns, args.topic)
    if data is None or not data["series"]:
        raise SystemExit("没有可用数据行（图像/IMU 均为空）")

    print(f"latency mode: aligned t0={data['t0_ns']} (mono) "
          f"image_domain={data['image_domain']} imu_domain={data['imu_domain']}")
    for s in data["series"]:
        st = s["stats"]
        print(f"{s['name']} [{s['kind']}]: n={st['n']} lat_ms "
              f"p50={st['p50_ms']} p95={st['p95_ms']} "
              f"p99={st['p99_ms']} max={st['max_ms']}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, ink2 = "#191919", "#666666"
    img_c, imu_c = "#257de0", "#f47230"   # 调色板 slot1/2（已过验证器）
    grid, axis_c = "#e7e7e7", "#c2c2c2"
    plt.rcParams.update({
        "axes.edgecolor": axis_c, "axes.labelcolor": ink,
        "xtick.color": ink2, "ytick.color": ink2, "text.color": ink,
        "grid.color": grid, "grid.linewidth": 0.8,
    })

    n_panels = len(data["series"])
    height = min(18.0, 1.2 + 2.3 * n_panels)
    fig, axes = plt.subplots(
        n_panels + 1, 1, figsize=(11, height), sharex=True,
        gridspec_kw={"height_ratios": [0.45] + [2.0] * n_panels})
    if n_panels + 1 == 1:
        axes = [axes]

    # 面板 0：两流采样覆盖 rug（对齐轴上缺口/密度一目了然）
    ax0 = axes[0]
    img_series = [s for s in data["series"] if s["kind"] == "image"]
    imu_series = [s for s in data["series"] if s["kind"] == "imu"]
    positions, colors, labels, offs = [], [], [], []
    if img_series:
        positions.append([p[0] for s in img_series for p in s["points"]])
        colors.append(img_c); labels.append("image"); offs.append(1)
    if imu_series:
        positions.append([p[0] for s in imu_series for p in s["points"]])
        colors.append(imu_c); labels.append("imu"); offs.append(0)
    ax0.eventplot(positions, colors=colors, lineoffsets=offs,
                  linelengths=0.7, linewidths=0.4)
    ax0.set_yticks(offs)
    ax0.set_yticklabels(labels)
    ax0.set_ylabel("coverage")
    ax0.set_title("%s — aligned mono axis (image domain=%s, imu domain=%s)"
                  % (args.title, data["image_domain"], data["imu_domain"]),
                  fontsize=10)
    ax0.grid(True, axis="x")

    # 面板 1..n：每流延时曲线（接收时刻 − 数据时间戳）
    for ax, s in zip(axes[1:], data["series"]):
        st = s["stats"]
        xs = [p[0] for p in s["points"]]
        ys = [p[1] for p in s["points"]]
        color = imu_c if s["kind"] == "imu" else img_c
        ax.scatter(xs, ys, s=2.5, color=color, alpha=0.35, linewidths=0)
        ax.axhline(st["p50_ms"], color=ink, linewidth=1.0, linestyle="--")
        ax.set_ylabel("recv − stamp (ms)")
        ax.set_title("%s [%s]  n=%d  p50=%.2f  p95=%.2f  p99=%.2f  max=%.2f ms"
                     % (s["name"], s["kind"], st["n"], st["p50_ms"],
                        st["p95_ms"], st["p99_ms"], st["max_ms"]), fontsize=9.5)
        ax.grid(True)
    axes[-1].set_xlabel("seconds since first sample (aligned, mono)")

    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    print("plot -> %s" % out_path)


def main():
    ap = argparse.ArgumentParser(
        description="Cam-IMU 时间戳绘图（diff=最近邻带符号偏差 / "
                    "latency=IMU 与 image 分面板接收延时）")
    ap.add_argument("--mode", choices=["diff", "latency"], default="diff",
                    help="diff=帧 t0 与最近 IMU 样本时间戳差（漂移/相位）；"
                         "latency=IMU 与 image 分面板，接收时刻−数据时间戳延时")
    ap.add_argument("--run-dir", default=None,
                    help="运行目录（自动发现按 topic 分文件 recorder_*.csv / 共享 .clock / "
                         "mipi_cam.eval.log；旧版 recorder.csv 回退兼容）")
    ap.add_argument("--csv", default=None,
                    help="单个 recorder CSV 路径（与 --run-dir 二选一；无 --run-dir 时必填）")
    ap.add_argument("--log", default=None,
                    help="驱动日志路径；默认 <run-dir>/mipi_cam.eval.log")
    ap.add_argument("--out", default=None,
                    help="输出 PNG；默认 <run-dir>/<mode 对应名>.png")
    ap.add_argument("--source", choices=["auto", "exposure", "stamp"], default="auto",
                    help="帧 t0 来源：exposure=可信触发（13 轮口径）/ stamp=CSV 帧戳"
                         "（回退）/ auto=优先 exposure")
    ap.add_argument("--topic", default=None,
                    help="图像 topic 过滤（diff=stamp 源单 topic；latency=只画该流）")
    ap.add_argument("--bucket-s", type=float, default=60.0, help="分桶宽度秒（默认 60）")
    ap.add_argument("--imu-hz", type=float, default=None,
                    help="IMU 标称频率（仅在样本不足无法实测周期时回退使用）")
    ap.add_argument("--title", default="Cam-IMU timestamp difference",
                    help="图标题（默认自动带 t0 来源副标注）")
    args = ap.parse_args()

    out_name = ("cam_imu_ts_diff.png" if args.mode == "diff"
                else "cam_imu_recv_latency.png")
    if args.run_dir:
        run_dir = os.path.abspath(args.run_dir)
        csv_paths = collect_recorder_csvs(run_dir)
        if not csv_paths:
            raise SystemExit(f"目录内无 recorder_*.csv / recorder.csv：{run_dir}")
        log_path = args.log or os.path.join(run_dir, "mipi_cam.eval.log")
        out_path = args.out or os.path.join(run_dir, out_name)
        clock_candidates = [clock_sidecar_path(run_dir)]
    else:
        if not args.csv:
            ap.error("需要 --run-dir 或 --csv")
        if not os.path.exists(args.csv):
            raise SystemExit(f"CSV 不存在：{args.csv}")
        csv_paths = [args.csv]
        csv_dir = os.path.dirname(os.path.abspath(args.csv))
        log_path = args.log
        out_path = args.out or os.path.join(csv_dir, out_name)
        # 单文件：<csv>.clock，找不到回退同目录共享旁车（传入单个 topic 文件时）
        clock_candidates = [args.csv + ".clock", clock_sidecar_path(csv_dir)]

    rows, _, csv_files = load_recorder_csvs(csv_paths)
    if not rows:
        raise SystemExit(f"CSV 无数据行：{', '.join(os.path.basename(p) for p in csv_paths)}")
    eval_text = ""
    if log_path and os.path.exists(log_path):
        with open(log_path, "r", encoding="utf-8", errors="replace") as f:
            eval_text = f.read()
    events = parse_eval_log(eval_text)
    offset = 0
    for clock_path in clock_candidates:
        if os.path.exists(clock_path):
            with open(clock_path, "r", encoding="utf-8") as f:
                off = parse_clock_sidecar(f.read())
                offset = off if off is not None else 0
            break

    if args.mode == "latency":
        _run_latency_mode(rows, offset, args, out_path)
        return

    data = collect_diff_points(rows, events, offset, args.source, args.topic,
                               imu_hz=args.imu_hz)
    if data is None:
        raise SystemExit("没有可配对数据：CSV 缺 IMU 行，或所选 source 无帧 t0"
                         "（--source stamp 可用 CSV 帧戳回退）")
    st = diff_stats(data["points"], args.bucket_s, data["imu_period_us"])
    if not st:
        raise SystemExit("配对点数为 0")

    src_note = ("exposure trig+exp/2 (trusted t0)" if data["source"] == "exposure"
                else "CSV image stamp (incl. readout delay)")
    print(f"source={data['source']} frames={data['frames']} "
          f"imu={data['imu_count']} (domain={data['imu_domain']}) "
          f"span={st['span_min']}min imu_period={data['imu_period_us']:.0f}us")
    if data["skipped_unpaired"]:
        print(f"note: {data['skipped_unpaired']} frames unpaired "
              f"(nearest IMU > 2 periods: coverage gap/stall), excluded")
    print(f"abs diff us: p50={st['abs_p50_us']} p99={st['abs_p99_us']} | "
          f"slope={st['slope_us_per_min']:+.2f}us/min "
          f"total={st['slope_total_us']:+.1f}us over {st['span_min']}min | "
          f"jumps={len(st['jumps'])}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, ink2 = "#191919", "#666666"
    blue, red = "#257de0", "#dc3c3d"
    grid, axis_c = "#e7e7e7", "#c2c2c2"
    plt.rcParams.update({
        "axes.edgecolor": axis_c, "axes.labelcolor": ink,
        "xtick.color": ink2, "ytick.color": ink2, "text.color": ink,
        "grid.color": grid, "grid.linewidth": 0.8,
    })

    xs = [p[0] for p in data["points"]]
    ys = [p[1] for p in data["points"]]
    half = data["imu_period_us"] / 2.0

    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(11, 7), gridspec_kw={"height_ratios": [2.2, 1]})
    ax1.scatter(xs, ys, s=2.5, color=blue, alpha=0.35, linewidths=0,
                label="per-frame nearest diff")
    bx = [b["t_s"] + args.bucket_s / 2 for b in st["buckets"]]
    by = [b["mean_us"] for b in st["buckets"]]
    ax1.plot(bx, by, "-o", color=ink, linewidth=1.5, markersize=3.5,
             label=f"bucket mean ({args.bucket_s:g}s)")
    x0, x1 = xs[0], xs[-1]
    slope_min = st["slope_us_per_min"]
    ax1.plot([x0, x1], [st["fit_intercept_us"] + slope_min * x0 / 60.0,
                        st["fit_intercept_us"] + slope_min * x1 / 60.0],
             color=ink, linewidth=1.2, linestyle="--",
             label=f"fit {slope_min:+.2f} us/min")
    ax1.axhline(half, color=ink2, linewidth=1.0, linestyle=":")
    ax1.axhline(-half, color=ink2, linewidth=1.0, linestyle=":",
                label="±T/2 phase envelope")
    for j in st["jumps"]:
        ax1.axvline(j["after_s"], color=red, linewidth=1.2, linestyle="--", alpha=0.8)
        ax1.text(j["after_s"], ax1.get_ylim()[1], f" jump {j['delta_us']:+.0f}us",
                 color=red, fontsize=8, va="top", ha="left")
    ax1.set_xlabel("seconds since first frame")
    ax1.set_ylabel("nearest IMU − frame t0 (us)")
    ax1.set_title("%s — %s" % (args.title, src_note))
    ax1.grid(True, linestyle="-", alpha=1.0)
    ax1.legend(loc="upper right", fontsize=8, framealpha=0.9)

    ax2.hist(ys, bins=80, color=blue, alpha=0.85)
    ax2.axvline(half, color=ink2, linewidth=1.0, linestyle=":")
    ax2.axvline(-half, color=ink2, linewidth=1.0, linestyle=":",
                label="±T/2 phase envelope")
    ax2.set_xlabel("signed diff (us)")
    ax2.set_ylabel("frames")
    ax2.set_title("diff distribution (n=%d, |diff| p50=%s us p99=%s us)"
                  % (st["points"], st["abs_p50_us"], st["abs_p99_us"]),
                  fontsize=10)
    ax2.grid(True, axis="y")
    ax2.legend(loc="upper right", fontsize=8, framealpha=0.9)

    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    print("plot -> %s" % out_path)


if __name__ == "__main__":
    main()
