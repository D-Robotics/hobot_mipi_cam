#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""评测数据解析：[EVAL] 埋点行 / recorder CSV（按 topic 分文件）/ 时钟旁车文件。

只认统一契约格式（见 docs/评测架构定稿.md 与 recorder_node.hpp）：
  [EVAL] ts_mono=<ns> event=<name> <key=value ...>
  topic,seq,stamp_ns,recv_mono_ns,width,height,encoding
  realtime_ns,mono_ns,offset_ns

recorder CSV 布局（v2）：每 topic 一个 recorder_<topic>.csv（topic 名 sanitize：
去前导 '/'、'/'→'_'，如 /imu_data -> recorder_imu_data.csv）；旧版所有 topic
混写单个 recorder.csv，collect_recorder_csvs 自动回退兼容（历史目录可复分析）。
时钟旁车 recorder.csv.clock 全 topic 共享一份。
解析鲁棒：坏行跳过并计数，不抛异常。
"""
import csv
import glob
import io
import os
from collections import deque
from typing import Dict, List, Optional, Tuple

RECORDER_LEGACY_CSV = "recorder.csv"       # 旧版混写单文件（兼容读）
RECORDER_TOPIC_GLOB = "recorder_*.csv"     # v2：每 topic 一个文件
CLOCK_SIDECAR = RECORDER_LEGACY_CSV + ".clock"


def _to_int(v: str) -> Optional[int]:
    try:
        return int(v)
    except (TypeError, ValueError):
        return None


def parse_eval_log(text: str, stats: Optional[Dict] = None) -> List[Dict]:
    """解析 [EVAL] 行 -> [{'ts_mono':int,'event':str,'kv':{str:int|str}}, ...]

    邻近重复行去重：launch 的 stdout 转发偶发把同一行写两次（ts_mono 会完全相同）。
    只比较最近 8 行，避免大日志常驻内存；去重条数写入 stats['duplicates']。
    """
    events = []
    recent = deque(maxlen=8)
    duplicates = 0
    for line in text.splitlines():
        line = line.strip()
        if not line.startswith("[EVAL] "):
            continue
        if line in recent:
            duplicates += 1
            continue
        recent.append(line)
        rest = line[len("[EVAL] "):]
        kv = {}
        parts = rest.split()
        ts_mono = None
        event = None
        for tok in parts:
            if "=" not in tok:
                continue
            k, v = tok.split("=", 1)
            if k == "ts_mono":
                ts_mono = _to_int(v)
            elif k == "event":
                event = v
            else:
                iv = _to_int(v)
                kv[k] = iv if iv is not None else v
        if ts_mono is None or event is None:
            continue
        events.append({"ts_mono": ts_mono, "event": event, "kv": kv})
    if stats is not None:
        stats["duplicates"] = duplicates
    return events


class RecRow:
    __slots__ = ("topic", "seq", "stamp_ns", "recv_mono_ns", "width", "height", "encoding")

    def __init__(self, topic, seq, stamp_ns, recv_mono_ns, width, height, encoding):
        self.topic = topic
        self.seq = seq
        self.stamp_ns = stamp_ns
        self.recv_mono_ns = recv_mono_ns
        self.width = width
        self.height = height
        self.encoding = encoding

    def __repr__(self):  # pragma: no cover
        return (f"RecRow({self.topic},seq={self.seq},stamp={self.stamp_ns},"
                f"recv={self.recv_mono_ns},{self.width}x{self.height},{self.encoding})")


def parse_recorder_csv(text: str):
    """解析 recorder CSV -> (rows, skipped_count)"""
    rows = []
    skipped = 0
    reader = csv.reader(io.StringIO(text))
    header_seen = False
    for fields in reader:
        if not fields or not fields[0]:
            continue
        if not header_seen:
            header_seen = True  # topic,seq,stamp_ns,...
            continue
        if len(fields) != 7:
            skipped += 1
            continue
        try:
            stamp = int(fields[2])
            recv = int(fields[3])
            w = int(fields[4])
            h = int(fields[5])
        except ValueError:
            skipped += 1
            continue
        rows.append(RecRow(fields[0], fields[1], stamp, recv, w, h, fields[6]))
    return rows, skipped


def topic_filename(topic: str) -> str:
    """topic -> recorder 文件名片段（与 C++ sanitize_topic 一致）：
    去前导 '/'，其余非 [A-Za-z0-9._-] 字符（含 '/'）→ '_'。"""
    out = []
    leading = True
    for c in topic:
        if leading and c == "/":
            continue
        leading = False
        ok = (c.isascii() and c.isalnum()) or c in "._-"
        out.append(c if ok else "_")
    return "".join(out)


def topic_csv_name(topic: str) -> str:
    """topic -> per-topic CSV 文件名（recorder_<sanitized>.csv）。"""
    return "recorder_" + topic_filename(topic) + ".csv"


def collect_recorder_csvs(run_dir: str) -> List[str]:
    """运行目录 -> 有序 CSV 路径列表。

    优先 v2 按 topic 分文件（recorder_*.csv，按文件名排序保证确定性）；
    无 per-topic 文件时回退旧版混写 recorder.csv（历史目录复分析）；
    两者皆无返回 []。
    """
    per_topic = sorted(glob.glob(os.path.join(run_dir, RECORDER_TOPIC_GLOB)))
    if per_topic:
        return per_topic
    legacy = os.path.join(run_dir, RECORDER_LEGACY_CSV)
    return [legacy] if os.path.exists(legacy) else []


def load_recorder_csvs(paths: List[str]) -> Tuple[List, int, List[Dict]]:
    """逐文件解析并合并（跨 topic 指标如配对/Cam-IMU 需要合并行）。

    -> (rows, skipped_total, [{'path','rows','skipped'}, ...])
    """
    rows = []
    skipped = 0
    files = []
    for path in paths:
        try:
            with open(path, "r", encoding="utf-8",
                      errors="replace") as f:
                text = f.read()
        except OSError:
            files.append({"path": path, "rows": 0, "skipped": 0, "error": "read_failed"})
            continue
        frows, fskip = parse_recorder_csv(text)
        rows.extend(frows)
        skipped += fskip
        files.append({"path": path, "rows": len(frows), "skipped": fskip})
    return rows, skipped, files


def clock_sidecar_path(run_dir: str) -> str:
    """运行目录 -> 共享时钟旁车路径（recorder.csv.clock）。"""
    return os.path.join(run_dir, CLOCK_SIDECAR)


def parse_clock_sidecar(text: str) -> Optional[int]:
    """解析时钟旁车文件 -> offset_ns（= realtime − monotonic）；失败返回 None"""
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("realtime_ns"):
            continue
        parts = line.split(",")
        if len(parts) != 3:
            continue
        off = _to_int(parts[2])
        if off is not None:
            return off
    return None
