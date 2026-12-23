#!/usr/bin/env python3
"""Live & Offline Replay Web Monitor for Social Interface Manager (SIM) Behavior Trees.

Works in two modes:
  - auto/live: Connects to ROS 2 (/social_interfaces/sim/bt_topology & bt_events) via rclpy
               and also serves offline .db3 replay logs.
  - replay:    Runs standalone with zero ROS 2 dependency, serving .db3 replay logs,
               CSV exports, and compiled .wav audio files.
"""

from __future__ import annotations

import argparse
import asyncio
from collections import deque
import csv
from datetime import datetime
import hashlib
import io
import json
import os
from pathlib import Path
import re
import sqlite3
import sys
import threading
from typing import Any, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
import uvicorn
import yaml

SQLITE_MAGIC = b"SQLite format 3\x00"

NODE_TYPE_NAMES = {
    0: "UNDEFINED",
    1: "ACTION",
    2: "CONDITION",
    3: "CONTROL",
    4: "DECORATOR",
    5: "SUBTREE",
}

NODE_STATUS_NAMES = {
    0: "IDLE",
    1: "RUNNING",
    2: "SUCCESS",
    3: "FAILURE",
    4: "SKIPPED",
}

CONTROL_TAGS = {
    "Sequence", "SequenceWithMemory", "ReactiveSequence", "Fallback",
    "ReactiveFallback", "Parallel", "ParallelAll", "Switch2", "Switch3",
    "Switch4", "Switch5", "Switch6", "IfThenElse", "WhileDoElse",
    "ManualSelector", "AsyncSequence", "AsyncFallback",
}

DECORATOR_TAGS = {
    "Inverter", "ForceSuccess", "ForceFailure", "Repeat", "RetryUntilSuccessful",
    "KeepRunningUntilFailure", "Timeout", "Delay", "Precondition", "RunOnce",
    "LoopString", "LoopDouble", "LoopInt", "TimeWindowCondition",
}


def strip_ros_args(argv: List[str]) -> List[str]:
    """Remove ROS 2 CLI arguments (`--ros-args ...`) so argparse works under launch_ros."""
    cleaned: List[str] = []
    skip = False
    for arg in argv:
        if arg == "--ros-args":
            skip = True
            continue
        if skip:
            if arg == "--":
                skip = False
            continue
        cleaned.append(arg)
    return cleaned


def resolve_share_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("social_interfaces"))
    except Exception:
        script_dir = Path(__file__).resolve().parent
        candidate = script_dir.parent
        if (candidate / "web_monitor").is_dir():
            return candidate
        share_candidate = candidate / "share" / "social_interfaces"
        if (share_candidate / "web_monitor").is_dir():
            return share_candidate
        return candidate


def load_yaml_safe(path: Optional[Path]) -> Dict[str, Any]:
    if not path or not path.is_file():
        return {}
    try:
        with path.open("r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
            return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def parse_tick_from_extra(extra_data: Optional[str]) -> int:
    if not extra_data:
        return 0
    m = re.search(r"tick=(\d+)", str(extra_data))
    return int(m.group(1)) if m else 0


def infer_node_type(tag: str, registered_types: Dict[str, int]) -> int:
    if tag == "SubTree":
        return 5
    if tag in registered_types:
        return registered_types[tag]
    if tag in CONTROL_TAGS:
        return 3
    if tag in DECORATOR_TAGS:
        return 4
    if tag.startswith("Check") or tag.endswith("Condition") and tag != "TimeWindowCondition":
        return 2
    return 1


def _connect_sqlite_ro(db_path: Path) -> sqlite3.Connection:
    try:
        conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True, check_same_thread=False)
        conn.row_factory = sqlite3.Row
        conn.execute("SELECT name FROM sqlite_master LIMIT 1").fetchall()
        return conn
    except sqlite3.OperationalError:
        conn = sqlite3.connect(str(db_path), check_same_thread=False)
        conn.row_factory = sqlite3.Row
        return conn


def _table_exists(conn: sqlite3.Connection, table_name: str) -> bool:
    row = conn.execute(
        "SELECT 1 FROM sqlite_master WHERE type='table' AND name=? LIMIT 1",
        (table_name,),
    ).fetchone()
    return row is not None


def _reconstruct_topology_from_xml(
    xml_text: str,
    nodes_rows: List[sqlite3.Row],
) -> Tuple[int, str, List[Dict[str, Any]]]:
    """Fallback topology builder for plain BT.CPP v4 SqliteLogger .db3 files."""
    if not xml_text:
        return 0, "BehaviorTree", []

    root = ET.fromstring(xml_text)
    main_tree_id = root.attrib.get("main_tree_to_execute", "")
    bt_map: Dict[str, ET.Element] = {}
    for elem in root.findall("BehaviorTree"):
        tid = elem.attrib.get("ID", "")
        if tid:
            bt_map[tid] = elem
            if not main_tree_id:
                main_tree_id = tid

    registered_types: Dict[str, int] = {}
    model = root.find("TreeNodesModel")
    if model is not None:
        for child in model:
            nid = child.attrib.get("ID", "")
            if child.tag == "Action":
                registered_types[nid] = 1
            elif child.tag == "Condition":
                registered_types[nid] = 2
            elif child.tag == "Control":
                registered_types[nid] = 3
            elif child.tag == "Decorator":
                registered_types[nid] = 4
            elif child.tag == "SubTree":
                registered_types[nid] = 5

    uid_by_fullpath: Dict[str, int] = {}
    for row in nodes_rows:
        fp = str(row["fullpath"] or "")
        uid = int(row["node_uid"])
        if fp:
            uid_by_fullpath[fp] = uid

    nodes_out: List[Dict[str, Any]] = []
    synthetic_uid = 10000

    def next_uid_for(full_path: str, name: str) -> int:
        nonlocal synthetic_uid
        if full_path in uid_by_fullpath:
            return uid_by_fullpath[full_path]
        if name in uid_by_fullpath:
            return uid_by_fullpath[name]
        # Try suffix match
        for fp, u in uid_by_fullpath.items():
            if fp.endswith("/" + name) or fp == name:
                return u
        synthetic_uid += 1
        return synthetic_uid

    def walk(elem: ET.Element, parent_uid: int, child_idx: int, prefix: str) -> int:
        tag = elem.tag
        inst_name = elem.attrib.get("name", elem.attrib.get("ID", tag))
        full_path = f"{prefix}/{inst_name}" if prefix else inst_name
        uid = next_uid_for(full_path, inst_name)
        ntype = infer_node_type(tag, registered_types)
        ports = {
            k: v for k, v in elem.attrib.items()
            if k not in ("name", "ID", "_autoremap")
        }
        nodes_out.append({
            "uid": uid,
            "parent_uid": parent_uid,
            "child_index": child_idx,
            "name": inst_name,
            "registration_name": elem.attrib.get("ID", tag) if tag == "SubTree" else tag,
            "full_path": full_path,
            "node_type": ntype,
            "ports": ports,
        })
        if tag == "SubTree":
            sub_id = elem.attrib.get("ID", "")
            sub_elem = bt_map.get(sub_id)
            if sub_elem is not None:
                for i, sub_child in enumerate(list(sub_elem)):
                    walk(sub_child, uid, i, full_path)
        else:
            for i, child in enumerate(list(elem)):
                walk(child, uid, i, prefix)
        return uid

    root_uid = 0
    main_bt = bt_map.get(main_tree_id)
    if main_bt is not None and len(list(main_bt)) > 0:
        root_uid = walk(list(main_bt)[0], 0, 0, "")
    return root_uid, (main_tree_id or "BehaviorTree"), nodes_out


def normalize_transition_timestamps_us(
    transitions: List[Dict[str, Any]],
    start_ts_us: int,
    reference_ts_us: List[int],
) -> None:
    """Align BT::SqliteLogger `Transitions.timestamp` onto microsecond epoch when possible.

    BT.CPP v4 SqliteLogger writes `timestamp` in nanoseconds since epoch on Linux, or
    occasionally relative/monotonic ticks depending on configuration. Detect scale cleanly.
    """
    if not transitions:
        return
    sample = transitions[0]["t_raw"]
    # Epoch nanoseconds (~1.7e18) -> microseconds
    if sample > 10**17:
        for tr in transitions:
            tr["t_us"] = int(tr["t_raw"] // 1000)
            tr["duration_us"] = int(tr["duration_raw"] // 1000)
        return
    # Epoch microseconds (~1.7e15)
    if sample > 10**14:
        for tr in transitions:
            tr["t_us"] = int(tr["t_raw"])
            tr["duration_us"] = int(tr["duration_raw"])
        return
    # Otherwise relative nanoseconds or microseconds -> anchor to start_ts_us or min ref
    anchor = start_ts_us or (min(reference_ts_us) if reference_ts_us else 0)
    span_raw = max(t["t_raw"] for t in transitions) - min(t["t_raw"] for t in transitions)
    # Heuristic: if span matches reference span better divided by 1000, raw is nanoseconds.
    div = 1
    if reference_ts_us and len(reference_ts_us) >= 2:
        ref_span = max(reference_ts_us) - min(reference_ts_us)
        if ref_span > 0 and span_raw > ref_span * 100:
            div = 1000
    elif sample > 10**9:
        div = 1000
    base = transitions[0]["t_raw"]
    for tr in transitions:
        tr["t_us"] = anchor + int((tr["t_raw"] - base) // div)
        tr["duration_us"] = int(tr["duration_raw"] // div)


class SqliteReplayLoader:
    """Reads enriched (or plain BT.CPP v4) .db3 logs into unified timeline + metrics."""

    def __init__(self, db_path: Path):
        self.db_path = Path(db_path)

    def read_summary(self) -> Dict[str, Any]:
        stat = self.db_path.stat()
        summary: Dict[str, Any] = {
            "filename": self.db_path.name,
            "path": str(self.db_path),
            "size_bytes": stat.st_size,
            "mtime_iso": datetime.fromtimestamp(stat.st_mtime).isoformat(timespec="seconds"),
            "tree_id": "unknown",
            "session_id": self.db_path.stem,
            "session_tag": "",
            "created_iso": "",
            "enriched": False,
            "node_count": 0,
            "transition_count": 0,
            "sign_event_count": 0,
            "duration_sec": 0.0,
        }
        conn = _connect_sqlite_ro(self.db_path)
        try:
            if _table_exists(conn, "SimSessionMeta"):
                summary["enriched"] = True
                meta = {
                    r["key"]: r["value"]
                    for r in conn.execute("SELECT key, value FROM SimSessionMeta").fetchall()
                }
                summary["tree_id"] = meta.get("tree_id", summary["tree_id"])
                summary["session_id"] = meta.get("session_id", summary["session_id"])
                summary["session_tag"] = meta.get("session_tag", "")
                summary["created_iso"] = meta.get("created_iso", "")
            if _table_exists(conn, "SimTopology"):
                summary["node_count"] = int(
                    conn.execute("SELECT COUNT(*) FROM SimTopology").fetchone()[0]
                )
            elif _table_exists(conn, "Nodes"):
                summary["node_count"] = int(
                    conn.execute("SELECT COUNT(*) FROM Nodes").fetchone()[0]
                )
            if _table_exists(conn, "Transitions"):
                row = conn.execute(
                    "SELECT COUNT(*), MIN(timestamp), MAX(timestamp) FROM Transitions"
                ).fetchone()
                summary["transition_count"] = int(row[0] or 0)
                if row[1] is not None and row[2] is not None:
                    span = int(row[2]) - int(row[1])
                    if int(row[2]) > 10**17:
                        summary["duration_sec"] = round(span / 1e9, 3)
                    elif int(row[2]) > 10**14:
                        summary["duration_sec"] = round(span / 1e6, 3)
                    else:
                        summary["duration_sec"] = round(span / 1e6, 3)
            if _table_exists(conn, "SimSignEvents"):
                summary["sign_event_count"] = int(
                    conn.execute("SELECT COUNT(*) FROM SimSignEvents").fetchone()[0]
                )
        finally:
            conn.close()
        return summary

    def load_session(self) -> Dict[str, Any]:
        conn = _connect_sqlite_ro(self.db_path)
        try:
            meta: Dict[str, str] = {}
            if _table_exists(conn, "SimSessionMeta"):
                meta = {
                    str(r["key"]): str(r["value"])
                    for r in conn.execute("SELECT key, value FROM SimSessionMeta").fetchall()
                }

            xml_source = ""
            if _table_exists(conn, "Definitions"):
                def_row = conn.execute(
                    "SELECT xml_tree FROM Definitions ORDER BY session_id ASC LIMIT 1"
                ).fetchone()
                if def_row is not None:
                    xml_source = str(def_row["xml_tree"] or "")

            nodes_rows = (
                conn.execute("SELECT fullpath, node_uid FROM Nodes").fetchall()
                if _table_exists(conn, "Nodes") else []
            )

            nodes: List[Dict[str, Any]] = []
            root_uid = int(meta.get("root_uid", "0") or "0")
            tree_id = meta.get("tree_id", "")

            if _table_exists(conn, "SimTopology"):
                topo_rows = conn.execute(
                    "SELECT node_uid, parent_uid, child_index, name, registration_name, "
                    "full_path, node_type, ports_json FROM SimTopology "
                    "ORDER BY parent_uid ASC, child_index ASC, node_uid ASC"
                ).fetchall()
                for r in topo_rows:
                    ports_obj: Dict[str, str] = {}
                    raw_ports = r["ports_json"] or "{}"
                    try:
                        parsed = json.loads(raw_ports)
                        if isinstance(parsed, dict):
                            ports_obj = {str(k): str(v) for k, v in parsed.items()}
                    except Exception:
                        pass
                    nodes.append({
                        "uid": int(r["node_uid"]),
                        "parent_uid": int(r["parent_uid"]),
                        "child_index": int(r["child_index"]),
                        "name": str(r["name"] or ""),
                        "registration_name": str(r["registration_name"] or ""),
                        "full_path": str(r["full_path"] or ""),
                        "node_type": int(r["node_type"]),
                        "ports": ports_obj,
                    })
                    if root_uid == 0 and int(r["parent_uid"]) == 0:
                        root_uid = int(r["node_uid"])

            if not nodes:
                root_uid, inferred_tree_id, nodes = _reconstruct_topology_from_xml(
                    xml_source, nodes_rows
                )
                if not tree_id:
                    tree_id = inferred_tree_id

            # Load Blackboard deltas
            bb_groups: Dict[Tuple[int, int], Dict[str, Any]] = {}
            bb_ts_refs: List[int] = []
            bb_change_count = 0
            if _table_exists(conn, "SimBlackboard"):
                bb_rows = conn.execute(
                    "SELECT timestamp_us, tick_index, is_full_snapshot, key, value "
                    "FROM SimBlackboard ORDER BY id ASC"
                ).fetchall()
                for r in bb_rows:
                    ts_us = int(r["timestamp_us"])
                    tick = int(r["tick_index"])
                    is_full = bool(r["is_full_snapshot"])
                    k = str(r["key"])
                    v = str(r["value"])
                    bb_ts_refs.append(ts_us)
                    bb_change_count += 1
                    gkey = (ts_us, tick)
                    if gkey not in bb_groups:
                        bb_groups[gkey] = {
                            "t_us": ts_us,
                            "tick": tick,
                            "kind": "blackboard",
                            "is_full": is_full,
                            "changes": {},
                        }
                    bb_groups[gkey]["is_full"] = bb_groups[gkey]["is_full"] or is_full
                    bb_groups[gkey]["changes"][k] = v

            # Load Sign events
            sign_events: List[Dict[str, Any]] = []
            sign_ts_refs: List[int] = []
            if _table_exists(conn, "SimSignEvents"):
                sign_rows = conn.execute(
                    "SELECT timestamp_us, tick_index, event_type, owner_id, priority, sign_id, "
                    "channel, mode, speed_limit_mps, audio_sign, led_sign, led_r, led_g, led_b, "
                    "led_pattern, led_freq_hz, led_ecu_id, display_title, display_message, "
                    "display_expression FROM SimSignEvents ORDER BY id ASC"
                ).fetchall()
                for r in sign_rows:
                    ts_us = int(r["timestamp_us"])
                    sign_ts_refs.append(ts_us)
                    sign_events.append({
                        "t_us": ts_us,
                        "tick": int(r["tick_index"]),
                        "kind": "sign",
                        "event_type": str(r["event_type"] or ""),
                        "owner_id": str(r["owner_id"] or ""),
                        "priority": int(r["priority"] if r["priority"] is not None else 3),
                        "sign_id": str(r["sign_id"] or ""),
                        "channel": str(r["channel"] or ""),
                        "mode": str(r["mode"] or ""),
                        "speed_limit_mps": float(r["speed_limit_mps"] or 0.0),
                        "audio_sign": str(r["audio_sign"] or ""),
                        "led_sign": str(r["led_sign"] or ""),
                        "led_r": int(r["led_r"] or 0),
                        "led_g": int(r["led_g"] or 0),
                        "led_b": int(r["led_b"] or 0),
                        "led_pattern": str(r["led_pattern"] or "off"),
                        "led_freq_hz": float(r["led_freq_hz"] or 0.0),
                        "led_ecu_id": int(r["led_ecu_id"] or 0),
                        "display_title": str(r["display_title"] or ""),
                        "display_message": str(r["display_message"] or ""),
                        "display_expression": str(r["display_expression"] or ""),
                    })

            # Load Transitions
            raw_transitions: List[Dict[str, Any]] = []
            if _table_exists(conn, "Transitions"):
                tr_rows = conn.execute(
                    "SELECT timestamp, node_uid, duration, state, extra_data "
                    "FROM Transitions ORDER BY timestamp ASC"
                ).fetchall()
                last_state_by_uid: Dict[int, int] = {}
                for r in tr_rows:
                    uid = int(r["node_uid"])
                    st = int(r["state"])
                    prev = last_state_by_uid.get(uid, 0)
                    last_state_by_uid[uid] = st
                    raw_transitions.append({
                        "t_raw": int(r["timestamp"]),
                        "t_us": int(r["timestamp"]),
                        "tick": parse_tick_from_extra(r["extra_data"]),
                        "kind": "transition",
                        "uid": uid,
                        "prev": prev,
                        "status": st,
                        "duration_raw": int(r["duration"] or 0),
                        "duration_us": int(r["duration"] or 0),
                    })

            start_meta_us = int(meta.get("start_timestamp_us", "0") or "0")
            normalize_transition_timestamps_us(
                raw_transitions,
                start_meta_us,
                bb_ts_refs + sign_ts_refs,
            )
            for tr in raw_transitions:
                tr.pop("t_raw", None)
                tr.pop("duration_raw", None)

            # Merge into chronological timeline
            kind_order = {"blackboard": 0, "transition": 1, "sign": 2}
            merged: List[Tuple[int, int, int, Dict[str, Any]]] = []
            seq = 0
            for item in bb_groups.values():
                merged.append((item["t_us"], kind_order["blackboard"], seq, item))
                seq += 1
            for item in raw_transitions:
                merged.append((item["t_us"], kind_order["transition"], seq, item))
                seq += 1
            for item in sign_events:
                merged.append((item["t_us"], kind_order["sign"], seq, item))
                seq += 1

            merged.sort(key=lambda x: (x[0], x[1], x[2]))
            timeline = [x[3] for x in merged]

            metrics = self._compute_metrics(
                nodes, timeline, raw_transitions, bb_change_count, sign_events
            )

            return {
                "meta": meta,
                "filename": self.db_path.name,
                "enriched": bool(meta),
                "topology": {
                    "session_id": meta.get("session_id", self.db_path.stem),
                    "tree_id": tree_id or "BehaviorTree",
                    "root_uid": root_uid,
                    "nodes": nodes,
                    "xml_source": xml_source,
                },
                "timeline": timeline,
                "metrics": metrics,
            }
        finally:
            conn.close()

    def _compute_metrics(
        self,
        nodes: List[Dict[str, Any]],
        timeline: List[Dict[str, Any]],
        transitions: List[Dict[str, Any]],
        bb_change_count: int,
        sign_events: List[Dict[str, Any]],
    ) -> Dict[str, Any]:
        start_t_us = timeline[0]["t_us"] if timeline else 0
        end_t_us = timeline[-1]["t_us"] if timeline else 0
        duration_sec = max(0.0, (end_t_us - start_t_us) / 1e6) if end_t_us > start_t_us else 0.0
        total_ticks = max((ev.get("tick", 0) for ev in timeline), default=0)

        priority_dur_us = {0: 0, 1: 0, 2: 0, 3: 0}
        sign_counts: Dict[str, int] = {}
        active_prio = 3
        last_sign_t_us = start_t_us
        for ev in sign_events:
            dt = max(0, ev["t_us"] - last_sign_t_us)
            priority_dur_us[active_prio] = priority_dur_us.get(active_prio, 0) + dt
            last_sign_t_us = ev["t_us"]
            if ev["event_type"] == "acquire":
                active_prio = int(ev.get("priority", 3))
                sid = ev.get("sign_id", "")
                if sid:
                    sign_counts[sid] = sign_counts.get(sid, 0) + 1
            elif ev["event_type"] == "release":
                if int(ev.get("priority", 3)) == active_prio:
                    active_prio = 3
        if end_t_us > last_sign_t_us:
            priority_dur_us[active_prio] = priority_dur_us.get(active_prio, 0) + (
                end_t_us - last_sign_t_us
            )

        node_meta = {n["uid"]: n for n in nodes}
        node_stats: Dict[int, Dict[str, Any]] = {}
        for tr in transitions:
            uid = int(tr["uid"])
            st = int(tr["status"])
            dur = int(tr.get("duration_us", 0))
            if uid not in node_stats:
                ninfo = node_meta.get(uid, {})
                node_stats[uid] = {
                    "uid": uid,
                    "name": ninfo.get("name", f"node_{uid}"),
                    "registration_name": ninfo.get("registration_name", ""),
                    "executions": 0,
                    "success": 0,
                    "failure": 0,
                    "running": 0,
                    "skipped": 0,
                    "idle": 0,
                    "total_duration_us": 0,
                    "avg_duration_us": 0.0,
                }
            rec = node_stats[uid]
            if st == 1:
                rec["running"] += 1
                rec["executions"] += 1
            elif st == 2:
                rec["success"] += 1
                rec["executions"] += 1
            elif st == 3:
                rec["failure"] += 1
                rec["executions"] += 1
            elif st == 4:
                rec["skipped"] += 1
            else:
                rec["idle"] += 1
            rec["total_duration_us"] += max(0, dur)

        for rec in node_stats.values():
            denom = max(1, rec["executions"])
            rec["avg_duration_us"] = round(rec["total_duration_us"] / denom, 1)

        return {
            "start_t_us": start_t_us,
            "end_t_us": end_t_us,
            "duration_sec": round(duration_sec, 3),
            "total_ticks": total_ticks,
            "total_events": len(timeline),
            "transition_count": len(transitions),
            "blackboard_change_count": bb_change_count,
            "sign_event_count": len(sign_events),
            "priority_duration_sec": {
                f"P{k}": round(v / 1e6, 3) for k, v in sorted(priority_dur_us.items())
            },
            "sign_counts": dict(sorted(sign_counts.items(), key=lambda x: -x[1])),
            "node_stats": {str(k): v for k, v in node_stats.items()},
        }

    def export_csv(self, kind: str) -> str:
        session = self.load_session()
        nodes_map = {n["uid"]: n for n in session["topology"]["nodes"]}
        start_us = session["metrics"]["start_t_us"]
        buf = io.StringIO()
        writer = csv.writer(buf)

        if kind == "transitions":
            writer.writerow([
                "rel_sec", "timestamp_us", "tick", "node_uid", "node_name",
                "registration_name", "prev_status", "status", "duration_us",
            ])
            for ev in session["timeline"]:
                if ev["kind"] != "transition":
                    continue
                n = nodes_map.get(ev["uid"], {})
                writer.writerow([
                    f"{(ev['t_us'] - start_us) / 1e6:.6f}",
                    ev["t_us"],
                    ev["tick"],
                    ev["uid"],
                    n.get("name", ""),
                    n.get("registration_name", ""),
                    NODE_STATUS_NAMES.get(ev["prev"], str(ev["prev"])),
                    NODE_STATUS_NAMES.get(ev["status"], str(ev["status"])),
                    ev["duration_us"],
                ])
        elif kind == "blackboard":
            writer.writerow(["rel_sec", "timestamp_us", "tick", "is_full", "key", "value"])
            for ev in session["timeline"]:
                if ev["kind"] != "blackboard":
                    continue
                rel = f"{(ev['t_us'] - start_us) / 1e6:.6f}"
                for k, v in ev["changes"].items():
                    writer.writerow([rel, ev["t_us"], ev["tick"], int(ev["is_full"]), k, v])
        elif kind == "signs":
            writer.writerow([
                "rel_sec", "timestamp_us", "tick", "event_type", "owner_id", "priority",
                "sign_id", "channel", "mode", "speed_limit_mps", "audio_sign",
                "led_sign", "led_r", "led_g", "led_b", "led_pattern", "led_freq_hz",
                "led_ecu_id", "display_title", "display_message", "display_expression",
            ])
            for ev in session["timeline"]:
                if ev["kind"] != "sign":
                    continue
                writer.writerow([
                    f"{(ev['t_us'] - start_us) / 1e6:.6f}",
                    ev["t_us"], ev["tick"], ev["event_type"], ev["owner_id"], ev["priority"],
                    ev["sign_id"], ev["channel"], ev["mode"], ev["speed_limit_mps"],
                    ev["audio_sign"], ev["led_sign"], ev["led_r"], ev["led_g"], ev["led_b"],
                    ev["led_pattern"], ev["led_freq_hz"], ev["led_ecu_id"],
                    ev["display_title"], ev["display_message"], ev["display_expression"],
                ])
        elif kind == "nodes":
            writer.writerow([
                "node_uid", "name", "registration_name", "executions",
                "success", "failure", "running", "skipped", "idle",
                "total_duration_us", "avg_duration_us",
            ])
            for st in session["metrics"]["node_stats"].values():
                writer.writerow([
                    st["uid"], st["name"], st["registration_name"], st["executions"],
                    st["success"], st["failure"], st["running"], st["skipped"], st["idle"],
                    st["total_duration_us"], st["avg_duration_us"],
                ])
        else:
            raise ValueError(f"Unsupported CSV export kind: {kind}")

        return buf.getvalue()


class RosLiveBridge:
    """Optional rclpy bridge streaming BtTopology & BtEvent to WebSocket clients."""

    def __init__(self) -> None:
        self.available = False
        self.running = False
        self.lock = threading.Lock()
        self.topology: Optional[Dict[str, Any]] = None
        self.statuses: Dict[str, int] = {}
        self.blackboard: Dict[str, str] = {}
        self.multimedia: Dict[str, Any] = {
            "active_sign_id": "",
            "active_priority": 3,
            "active_speed_limit_mps": 0.4,
            "active_audio_sign": "",
            "active_led_sign": "",
            "active_led_r": 0,
            "active_led_g": 0,
            "active_led_b": 0,
            "active_led_pattern": "off",
            "active_led_freq_hz": 0.0,
            "active_led_ecu_id": 0,
            "active_display_title": "",
            "active_display_message": "",
            "active_display_expression": "",
        }
        self.tick_index = 0
        self.last_event_ts_us = 0
        self.recent_events: deque = deque(maxlen=400)
        self._clients: set = set()
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._node = None
        self._executor = None
        self._thread: Optional[threading.Thread] = None

    def set_event_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    def add_client(self, ws: WebSocket) -> None:
        with self.lock:
            self._clients.add(ws)

    def remove_client(self, ws: WebSocket) -> None:
        with self.lock:
            self._clients.discard(ws)

    def snapshot_state(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "connected": self.topology is not None,
                "tick_index": self.tick_index,
                "last_event_ts_us": self.last_event_ts_us,
                "statuses": dict(self.statuses),
                "blackboard": dict(self.blackboard),
                "multimedia": dict(self.multimedia),
                "recent_events": list(self.recent_events),
            }

    def start(self) -> bool:
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from social_signs_msgs.msg import BtEvent, BtTopology
        except Exception as exc:
            print(f"[bt_monitor_web] ROS 2 live bridge disabled ({exc}).", file=sys.stderr)
            return False

        self.available = True
        try:
            if not rclpy.ok():
                rclpy.init(args=[])
            node = rclpy.create_node("bt_monitor_web_bridge")
            self._node = node

            topo_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            ev_qos = QoSProfile(
                depth=50,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            node.create_subscription(
                BtTopology, "/social_interfaces/sim/bt_topology", self._on_topology, topo_qos
            )
            node.create_subscription(
                BtEvent, "/social_interfaces/sim/bt_events", self._on_event, ev_qos
            )

            executor = SingleThreadedExecutor()
            executor.add_node(node)
            self._executor = executor
            self.running = True
            self._thread = threading.Thread(target=self._spin_loop, daemon=True)
            self._thread.start()
            print("[bt_monitor_web] ROS 2 live bridge subscribed to /social_interfaces/sim/bt_*")
            return True
        except Exception as exc:
            print(f"[bt_monitor_web] Failed to start ROS 2 live bridge: {exc}", file=sys.stderr)
            return False

    def _spin_loop(self) -> None:
        import rclpy
        try:
            while self.running and rclpy.ok():
                self._executor.spin_once(timeout_sec=0.1)
        except Exception:
            pass

    def stop(self) -> None:
        self.running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        try:
            if self._node is not None:
                self._node.destroy_node()
                self._node = None
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    def _broadcast(self, payload: Dict[str, Any]) -> None:
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        with self.lock:
            clients = list(self._clients)
        if not clients:
            return
        text = json.dumps(payload)

        async def _send_all() -> None:
            dead: List[WebSocket] = []
            for ws in clients:
                try:
                    await ws.send_text(text)
                except Exception:
                    dead.append(ws)
            if dead:
                with self.lock:
                    for ws in dead:
                        self._clients.discard(ws)

        asyncio.run_coroutine_threadsafe(_send_all(), loop)

    def _on_topology(self, msg: Any) -> None:
        nodes = []
        for n in msg.nodes:
            ports = {k: v for k, v in zip(n.port_keys, n.port_values)}
            nodes.append({
                "uid": int(n.uid),
                "parent_uid": int(n.parent_uid),
                "child_index": int(n.child_index),
                "name": str(n.name),
                "registration_name": str(n.registration_name),
                "full_path": str(n.full_path),
                "node_type": int(n.node_type),
                "ports": ports,
            })
        topo = {
            "session_id": str(msg.session_id),
            "tree_id": str(msg.tree_id),
            "sqlite_log_path": str(msg.sqlite_log_path),
            "root_uid": int(msg.root_uid),
            "xml_source": str(msg.xml_source),
            "nodes": nodes,
        }
        with self.lock:
            self.topology = topo
            self.statuses = {str(n["uid"]): 0 for n in nodes}
            self.blackboard = {}
            self.recent_events.clear()
            self.tick_index = 0
        self._broadcast({"type": "topology", "topology": topo})

    def _on_event(self, msg: Any) -> None:
        transitions = [
            {
                "t_us": int(tr.timestamp_us),
                "uid": int(tr.node_uid),
                "prev": int(tr.prev_status),
                "status": int(tr.current_status),
                "duration_us": int(tr.duration_us),
            }
            for tr in msg.transitions
        ]
        bb_deltas = {str(p.key): str(p.value) for p in msg.blackboard_deltas}
        multimedia = {
            "active_sign_id": str(msg.active_sign_id),
            "active_priority": int(msg.active_priority),
            "active_speed_limit_mps": float(msg.active_speed_limit_mps),
            "active_audio_sign": str(msg.active_audio_sign),
            "active_led_sign": str(msg.active_led_sign),
            "active_led_r": int(msg.active_led_r),
            "active_led_g": int(msg.active_led_g),
            "active_led_b": int(msg.active_led_b),
            "active_led_pattern": str(msg.active_led_pattern or "off"),
            "active_led_freq_hz": float(msg.active_led_freq_hz),
            "active_led_ecu_id": int(msg.active_led_ecu_id),
            "active_display_title": str(msg.active_display_title),
            "active_display_message": str(msg.active_display_message),
            "active_display_expression": str(msg.active_display_expression),
        }
        ev_dict = {
            "tick_index": int(msg.tick_index),
            "t_us": int(msg.timestamp_us),
            "is_keyframe": bool(msg.is_keyframe),
            "transitions": transitions,
            "blackboard_deltas": bb_deltas,
            "multimedia": multimedia,
        }
        with self.lock:
            self.tick_index = int(msg.tick_index)
            self.last_event_ts_us = int(msg.timestamp_us)
            if msg.is_keyframe and msg.snapshot_node_uids:
                self.statuses = {
                    str(u): int(s)
                    for u, s in zip(msg.snapshot_node_uids, msg.snapshot_node_statuses)
                }
            for tr in transitions:
                self.statuses[str(tr["uid"])] = tr["status"]
            self.blackboard.update(bb_deltas)
            self.multimedia = multimedia
            if transitions or bb_deltas:
                self.recent_events.append(ev_dict)

        self._broadcast({"type": "event", "event": ev_dict})


def make_log_id(path: Path) -> str:
    return hashlib.sha1(str(path.resolve()).encode("utf-8")).hexdigest()[:16]


def create_app(
    *,
    mode: str = "auto",
    log_dir: Path,
    preselected_log: Optional[Path] = None,
    web_dir: Path,
    sounds_dir: Optional[Path] = None,
    audio_catalog_path: Optional[Path] = None,
    led_catalog_path: Optional[Path] = None,
    bridge: Optional[RosLiveBridge] = None,
) -> FastAPI:
    app = FastAPI(title="SIM Behavior Tree Monitor & Replay")

    log_dir = Path(os.path.expanduser(str(log_dir))).resolve()
    upload_dir = log_dir / "_uploads"
    log_dir.mkdir(parents=True, exist_ok=True)
    upload_dir.mkdir(parents=True, exist_ok=True)

    log_registry: Dict[str, Path] = {}
    preselected_id: Optional[str] = None

    def register_log(p: Path) -> str:
        resolved = p.resolve()
        lid = make_log_id(resolved)
        log_registry[lid] = resolved
        return lid

    if preselected_log is not None:
        p = Path(os.path.expanduser(str(preselected_log))).resolve()
        if p.is_file():
            preselected_id = register_log(p)

    def scan_logs() -> List[Dict[str, Any]]:
        found: List[Path] = []
        for root_p in (log_dir, upload_dir):
            if root_p.is_dir():
                found.extend(sorted(root_p.glob("*.db3")))
        if preselected_log is not None:
            pp = Path(os.path.expanduser(str(preselected_log))).resolve()
            if pp.is_file() and pp not in [f.resolve() for f in found]:
                found.append(pp)

        unique: Dict[str, Path] = {}
        for f in found:
            unique[str(f.resolve())] = f.resolve()

        items: List[Dict[str, Any]] = []
        for path in unique.values():
            lid = register_log(path)
            try:
                summary = SqliteReplayLoader(path).read_summary()
            except Exception as exc:
                summary = {
                    "filename": path.name,
                    "path": str(path),
                    "size_bytes": path.stat().st_size,
                    "mtime_iso": "",
                    "tree_id": "error",
                    "session_id": path.stem,
                    "error": str(exc),
                }
            summary["id"] = lid
            summary["is_preselected"] = (lid == preselected_id)
            items.append(summary)

        items.sort(key=lambda x: (x.get("is_preselected", False), x.get("mtime_iso", "")), reverse=True)
        return items

    audio_catalog = load_yaml_safe(audio_catalog_path).get("signs", {})
    led_catalog = load_yaml_safe(led_catalog_path).get("signs", {})

    if web_dir.is_dir():
        app.mount(
            "/static",
            StaticFiles(directory=str(web_dir), follow_symlink=True),
            name="static",
        )

    @app.on_event("startup")
    async def _on_startup() -> None:
        if bridge is not None:
            bridge.set_event_loop(asyncio.get_running_loop())

    @app.get("/", response_class=HTMLResponse)
    async def index() -> HTMLResponse:
        html_path = web_dir / "index.html"
        if not html_path.is_file():
            raise HTTPException(status_code=404, detail="web_monitor/index.html not found")
        return HTMLResponse(html_path.read_text(encoding="utf-8"))

    @app.get("/api/info")
    async def api_info() -> Dict[str, Any]:
        return {
            "mode": mode,
            "ros_available": bool(bridge and bridge.available),
            "live_connected": bool(bridge and bridge.topology is not None),
            "log_dir": str(log_dir),
            "preselected_log_id": preselected_id,
            "audio_catalog": audio_catalog,
            "led_catalog": led_catalog,
        }

    @app.get("/api/logs")
    async def api_logs() -> Dict[str, Any]:
        return {"logs": scan_logs()}

    @app.post("/api/logs/upload")
    async def api_upload_log(request: Request, filename: str = Query("uploaded.db3")) -> Dict[str, Any]:
        raw = await request.body()
        if len(raw) < 100 or not raw.startswith(SQLITE_MAGIC):
            raise HTTPException(status_code=400, detail="Arquivo inválido: não é um banco SQLite .db3 válido.")
        safe_name = re.sub(r"[^A-Za-z0-9._-]", "_", Path(filename).name)
        if not safe_name.endswith(".db3"):
            safe_name += ".db3"
        dest = upload_dir / safe_name
        if dest.exists():
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            dest = upload_dir / f"{dest.stem}_{stamp}.db3"
        dest.write_bytes(raw)
        try:
            summary = SqliteReplayLoader(dest).read_summary()
        except Exception as exc:
            dest.unlink(missing_ok=True)
            raise HTTPException(status_code=400, detail=f"Falha ao ler log BT .db3: {exc}")
        lid = register_log(dest)
        summary["id"] = lid
        return summary

    def _resolve_log(log_id: str) -> Path:
        if log_id not in log_registry:
            scan_logs()
        path = log_registry.get(log_id)
        if path is None or not path.is_file():
            raise HTTPException(status_code=404, detail="Log .db3 não encontrado.")
        return path

    @app.get("/api/logs/{log_id}/session")
    async def api_log_session(log_id: str) -> JSONResponse:
        path = _resolve_log(log_id)
        try:
            data = SqliteReplayLoader(path).load_session()
            return JSONResponse(data)
        except Exception as exc:
            raise HTTPException(status_code=500, detail=f"Erro ao carregar sessão: {exc}")

    @app.get("/api/logs/{log_id}/export.csv")
    async def api_export_csv(
        log_id: str,
        kind: str = Query("transitions", pattern="^(transitions|blackboard|signs|nodes)$"),
    ) -> StreamingResponse:
        path = _resolve_log(log_id)
        try:
            csv_text = SqliteReplayLoader(path).export_csv(kind)
        except Exception as exc:
            raise HTTPException(status_code=500, detail=f"Erro ao exportar CSV: {exc}")
        out_name = f"{path.stem}_{kind}.csv"
        return StreamingResponse(
            io.BytesIO(csv_text.encode("utf-8")),
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="{out_name}"'},
        )

    @app.get("/api/sounds/{filename}")
    async def api_sound(filename: str) -> FileResponse:
        if not sounds_dir or not sounds_dir.is_dir():
            raise HTTPException(status_code=404, detail="Diretório de sons não configurado.")
        safe = Path(filename).name
        if safe != filename or ".." in filename or "/" in filename or "\\" in filename:
            raise HTTPException(status_code=400, detail="Nome de arquivo inválido.")
        if not safe.endswith((".wav", ".mp3", ".ogg")):
            raise HTTPException(status_code=400, detail="Extensão de áudio não suportada.")
        target = sounds_dir / safe
        if not target.is_file():
            raise HTTPException(status_code=404, detail="Arquivo de áudio não encontrado.")
        media_type = "audio/wav" if safe.endswith(".wav") else "audio/mpeg"
        return FileResponse(str(target.resolve()), media_type=media_type)

    @app.websocket("/ws/live")
    async def ws_live(websocket: WebSocket) -> None:
        await websocket.accept()
        if bridge is None:
            await websocket.send_text(json.dumps({
                "type": "status",
                "ros_available": False,
                "message": "Modo replay standalone (ROS 2 desabilitado).",
            }))
            try:
                while True:
                    await websocket.receive_text()
            except WebSocketDisconnect:
                return

        bridge.add_client(websocket)
        try:
            await websocket.send_text(json.dumps({
                "type": "init",
                "ros_available": bridge.available,
                "topology": bridge.topology,
                "state": bridge.snapshot_state(),
            }))
            while True:
                await websocket.receive_text()
        except WebSocketDisconnect:
            pass
        finally:
            bridge.remove_client(websocket)

    return app


def main(argv: Optional[List[str]] = None) -> int:
    raw_argv = sys.argv[1:] if argv is None else argv
    cleaned_argv = strip_ros_args(raw_argv)

    share_dir = resolve_share_dir()
    parser = argparse.ArgumentParser(
        description="Monitor Web Live & Replay para Behavior Trees do SIM."
    )
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--mode", choices=["auto", "live", "replay"], default="auto")
    parser.add_argument("--log-dir", default="~/.ros/social_interfaces/logs")
    parser.add_argument("--log", default="", help="Caminho de um arquivo .db3 para pré-selecionar.")
    parser.add_argument("--web-dir", default=str(share_dir / "web_monitor"))
    parser.add_argument("--sounds-dir", default=str(share_dir / "sounds" / "compiled"))
    parser.add_argument("--audio-catalog", default=str(share_dir / "config" / "audio_catalog.yaml"))
    parser.add_argument("--led-catalog", default=str(share_dir / "config" / "led_catalog.yaml"))
    args, _ = parser.parse_known_args(cleaned_argv)

    bridge: Optional[RosLiveBridge] = None
    if args.mode in ("auto", "live"):
        candidate = RosLiveBridge()
        if candidate.start():
            bridge = candidate
        elif args.mode == "live":
            print("[bt_monitor_web] Erro: modo 'live' solicitado mas ROS 2 não está disponível.", file=sys.stderr)
            return 1

    app = create_app(
        mode=args.mode,
        log_dir=Path(args.log_dir),
        preselected_log=Path(args.log) if args.log else None,
        web_dir=Path(args.web_dir),
        sounds_dir=Path(args.sounds_dir),
        audio_catalog_path=Path(args.audio_catalog),
        led_catalog_path=Path(args.led_catalog),
        bridge=bridge,
    )

    print(f"[bt_monitor_web] Servindo em http://localhost:{args.port} (mode={args.mode}, log_dir={args.log_dir})")
    try:
        uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
    finally:
        if bridge is not None:
            bridge.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

