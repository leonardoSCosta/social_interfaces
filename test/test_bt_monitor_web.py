#!/usr/bin/env python3
"""Unit tests for bt_monitor_web.py (SqliteReplayLoader + FastAPI HTTP endpoints via stdlib)."""

from importlib.machinery import SourceFileLoader
import importlib.util
import json
from pathlib import Path
import socket
import sqlite3
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

import uvicorn

PKG_DIR = Path(__file__).resolve().parent.parent
SCRIPT_PATH = PKG_DIR / "scripts" / "bt_monitor_web.py"

loader = SourceFileLoader("bt_monitor_web", str(SCRIPT_PATH))
spec = importlib.util.spec_from_loader(loader.name, loader)
bt_monitor_web = importlib.util.module_from_spec(spec)
loader.exec_module(bt_monitor_web)


SAMPLE_XML = """<?xml version="1.0" encoding="UTF-8"?>
<root BTCPP_format="4" main_tree_to_execute="TestTree">
  <BehaviorTree ID="TestTree">
    <ReactiveFallback name="Root">
      <ReactiveSequence name="P0">
        <CheckSocialPredicate key="safety_p0_active" op="==" value="true"/>
        <EmitSocialSign name="Stop" sign="emergency_stop" priority="0"/>
      </ReactiveSequence>
      <EmitSocialSign name="Passive" sign="passive_navigation" priority="3"/>
    </ReactiveFallback>
  </BehaviorTree>
</root>
"""


def find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def create_enriched_db(path: Path) -> None:
    conn = sqlite3.connect(str(path))
    conn.executescript(
        """
        CREATE TABLE Definitions (session_id INTEGER PRIMARY KEY AUTOINCREMENT, date TEXT NOT NULL, xml_tree TEXT NOT NULL);
        CREATE TABLE Nodes (session_id INTEGER NOT NULL, fullpath VARCHAR, node_uid INTEGER NOT NULL);
        CREATE TABLE Transitions (timestamp INTEGER PRIMARY KEY NOT NULL, session_id INTEGER NOT NULL, node_uid INTEGER NOT NULL, duration INTEGER, state INTEGER NOT NULL, extra_data VARCHAR);
        CREATE TABLE SimSessionMeta (key TEXT PRIMARY KEY, value TEXT);
        CREATE TABLE SimTopology (node_uid INTEGER PRIMARY KEY, parent_uid INTEGER, child_index INTEGER, name TEXT, registration_name TEXT, full_path TEXT, node_type INTEGER, ports_json TEXT);
        CREATE TABLE SimBlackboard (id INTEGER PRIMARY KEY AUTOINCREMENT, timestamp_us INTEGER NOT NULL, tick_index INTEGER NOT NULL, is_full_snapshot INTEGER NOT NULL, key TEXT NOT NULL, value TEXT NOT NULL);
        CREATE TABLE SimSignEvents (
          id INTEGER PRIMARY KEY AUTOINCREMENT, timestamp_us INTEGER NOT NULL, tick_index INTEGER NOT NULL,
          event_type TEXT NOT NULL, owner_id TEXT, priority INTEGER, sign_id TEXT, channel TEXT, mode TEXT,
          speed_limit_mps REAL, audio_sign TEXT, led_sign TEXT, led_r INTEGER, led_g INTEGER, led_b INTEGER,
          led_pattern TEXT, led_freq_hz REAL, led_ecu_id INTEGER, display_title TEXT, display_message TEXT,
          display_expression TEXT
        );
        """
    )
    conn.execute("INSERT INTO Definitions(date, xml_tree) VALUES ('2026-12-23', ?)", (SAMPLE_XML,))
    nodes = [
        (1, 0, 0, "Root", "ReactiveFallback", "Root", 3, "{}"),
        (2, 1, 0, "P0", "ReactiveSequence", "P0", 3, "{}"),
        (3, 2, 0, "CheckSafety", "CheckSocialPredicate", "CheckSafety", 2, '{"key":"safety_p0_active","value":"true"}'),
        (4, 2, 1, "Stop", "EmitSocialSign", "Stop", 1, '{"sign":"emergency_stop","priority":"0"}'),
        (5, 1, 1, "Passive", "EmitSocialSign", "Passive", 1, '{"sign":"passive_navigation","priority":"3"}'),
    ]
    for uid, puid, cidx, name, reg, fp, ntype, pjson in nodes:
        conn.execute("INSERT INTO Nodes VALUES (1, ?, ?)", (fp, uid))
        conn.execute("INSERT INTO SimTopology VALUES (?, ?, ?, ?, ?, ?, ?, ?)", (uid, puid, cidx, name, reg, fp, ntype, pjson))

    base_us = 1766500000_000000
    conn.executemany(
        "INSERT INTO SimSessionMeta VALUES (?, ?)",
        [
            ("schema_version", "1"),
            ("session_id", "unit_enriched"),
            ("session_tag", "smoke"),
            ("tree_id", "TestTree"),
            ("root_uid", "1"),
            ("start_timestamp_us", str(base_us)),
        ],
    )
    conn.executemany(
        "INSERT INTO Transitions VALUES (?, 1, ?, ?, ?, ?)",
        [
            (base_us * 1000 + 1_000_000, 1, 0, 1, "tick=1"),
            (base_us * 1000 + 2_000_000, 5, 0, 1, "tick=1"),
            (base_us * 1000 + 1_000_000_000, 3, 0, 2, "tick=2"),
            (base_us * 1000 + 1_001_000_000, 4, 0, 1, "tick=2"),
            (base_us * 1000 + 1_002_000_000, 5, 1000_000_000, 0, "tick=2"),
        ],
    )
    conn.executemany(
        "INSERT INTO SimBlackboard(timestamp_us, tick_index, is_full_snapshot, key, value) VALUES (?, ?, ?, ?, ?)",
        [
            (base_us + 500, 1, 1, "safety_p0_active", "false"),
            (base_us + 500, 1, 1, "local", "corridor"),
            (base_us + 999_000, 2, 0, "safety_p0_active", "true"),
        ],
    )
    conn.execute(
        """INSERT INTO SimSignEvents(
            timestamp_us, tick_index, event_type, owner_id, priority, sign_id, channel, mode,
            speed_limit_mps, audio_sign, led_sign, led_r, led_g, led_b, led_pattern, led_freq_hz,
            led_ecu_id, display_title, display_message, display_expression
        ) VALUES (?, 2, 'acquire', 'Stop', 0, 'emergency_stop', 'multimodal', 'sustained',
                  0.0, 'heavy_vehicle_alert', 'emergency_stop', 255, 0, 0, 'blink', 4.0, 20,
                  'PARADA', 'Aguarde', 'alert')""",
        (base_us + 1_001_500,),
    )
    conn.commit()
    conn.close()


def create_plain_btcpp_db(path: Path) -> None:
    conn = sqlite3.connect(str(path))
    conn.executescript(
        """
        CREATE TABLE Definitions (session_id INTEGER PRIMARY KEY AUTOINCREMENT, date TEXT NOT NULL, xml_tree TEXT NOT NULL);
        CREATE TABLE Nodes (session_id INTEGER NOT NULL, fullpath VARCHAR, node_uid INTEGER NOT NULL);
        CREATE TABLE Transitions (timestamp INTEGER PRIMARY KEY NOT NULL, session_id INTEGER NOT NULL, node_uid INTEGER NOT NULL, duration INTEGER, state INTEGER NOT NULL, extra_data VARCHAR);
        """
    )
    conn.execute("INSERT INTO Definitions(date, xml_tree) VALUES ('2026-12-23', ?)", (SAMPLE_XML,))
    conn.executemany(
        "INSERT INTO Nodes VALUES (1, ?, ?)",
        [("Root", 10), ("P0", 11), ("CheckSocialPredicate", 12), ("Stop", 13), ("Passive", 14)],
    )
    conn.executemany(
        "INSERT INTO Transitions VALUES (?, 1, ?, ?, ?, ?)",
        [(1000, 10, 0, 1, ""), (2000, 14, 0, 1, "")],
    )
    conn.commit()
    conn.close()


class TestBtMonitorWeb(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.log_dir = Path(self.tmp.name)
        self.enriched = self.log_dir / "sim_bt_enriched.db3"
        self.plain = self.log_dir / "plain_btcpp.db3"
        create_enriched_db(self.enriched)
        create_plain_btcpp_db(self.plain)

        self.app = bt_monitor_web.create_app(
            mode="replay",
            log_dir=self.log_dir,
            preselected_log=self.enriched,
            web_dir=PKG_DIR / "web_monitor",
            sounds_dir=PKG_DIR / "sounds" / "compiled",
            audio_catalog_path=PKG_DIR / "config" / "audio_catalog.yaml",
            led_catalog_path=PKG_DIR / "config" / "led_catalog.yaml",
            bridge=None,
        )
        self.port = find_free_port()
        self.base = f"http://127.0.0.1:{self.port}"
        config = uvicorn.Config(self.app, host="127.0.0.1", port=self.port, log_level="error")
        self.server = uvicorn.Server(config)
        self.thread = threading.Thread(target=self.server.run, daemon=True)
        self.thread.start()

        for _ in range(50):
            try:
                with urllib.request.urlopen(f"{self.base}/api/info", timeout=1):
                    break
            except Exception:
                time.sleep(0.05)

    def tearDown(self) -> None:
        self.server.should_exit = True
        self.thread.join(timeout=3.0)
        self.tmp.cleanup()

    def _get(self, path: str):
        with urllib.request.urlopen(f"{self.base}{path}", timeout=3) as resp:
            return resp.status, dict(resp.headers), resp.read()

    def _post(self, path: str, body: bytes):
        req = urllib.request.Request(
            f"{self.base}{path}",
            data=body,
            method="POST",
            headers={"Content-Type": "application/octet-stream"},
        )
        try:
            with urllib.request.urlopen(req, timeout=3) as resp:
                return resp.status, resp.read()
        except urllib.error.HTTPError as err:
            return err.code, err.read()

    def test_info_and_logs_listing(self) -> None:
        status, _, raw = self._get("/api/info")
        self.assertEqual(status, 200)
        info = json.loads(raw)
        self.assertEqual(info["mode"], "replay")
        self.assertIn("heavy_vehicle_alert", info["audio_catalog"])

        status, _, raw = self._get("/api/logs")
        self.assertEqual(status, 200)
        logs = json.loads(raw)["logs"]
        self.assertEqual(len(logs), 2)
        self.assertEqual({l["filename"] for l in logs}, {"sim_bt_enriched.db3", "plain_btcpp.db3"})

    def test_enriched_session_and_csv_exports(self) -> None:
        logs = json.loads(self._get("/api/logs")[2])["logs"]
        enriched_id = next(l["id"] for l in logs if l["filename"] == "sim_bt_enriched.db3")

        status, _, raw = self._get(f"/api/logs/{enriched_id}/session")
        self.assertEqual(status, 200)
        sess = json.loads(raw)
        self.assertTrue(sess["enriched"])
        self.assertEqual(len(sess["topology"]["nodes"]), 5)
        self.assertEqual(sess["metrics"]["transition_count"], 5)
        self.assertEqual(sess["metrics"]["sign_event_count"], 1)
        self.assertEqual(sess["metrics"]["sign_counts"]["emergency_stop"], 1)
        self.assertGreater(len(sess["timeline"]), 5)

        for kind in ("transitions", "blackboard", "signs", "nodes"):
            status, headers, raw_csv = self._get(f"/api/logs/{enriched_id}/export.csv?kind={kind}")
            self.assertEqual(status, 200)
            ct = headers.get("content-type", headers.get("Content-Type", ""))
            self.assertIn("text/csv", ct)
            self.assertGreater(len(raw_csv.decode("utf-8").splitlines()), 1)

    def test_plain_btcpp_fallback_xml_topology(self) -> None:
        logs = json.loads(self._get("/api/logs")[2])["logs"]
        plain_id = next(l["id"] for l in logs if l["filename"] == "plain_btcpp.db3")
        status, _, raw = self._get(f"/api/logs/{plain_id}/session")
        self.assertEqual(status, 200)
        sess = json.loads(raw)
        self.assertFalse(sess["enriched"])
        self.assertEqual(sess["topology"]["tree_id"], "TestTree")
        self.assertEqual(len(sess["topology"]["nodes"]), 5)

    def test_upload_and_sound_serving(self) -> None:
        status, raw = self._post("/api/logs/upload?filename=uploaded_copy.db3", self.enriched.read_bytes())
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(raw)["transition_count"], 5)

        status_bad, _ = self._post("/api/logs/upload?filename=bad.db3", b"not a sqlite file")
        self.assertEqual(status_bad, 400)

        if (PKG_DIR / "sounds" / "compiled" / "interaction_success.wav").is_file():
            status_w, headers_w, _ = self._get("/api/sounds/interaction_success.wav")
            self.assertEqual(status_w, 200)
            ct = headers_w.get("content-type", headers_w.get("Content-Type", ""))
            self.assertIn("audio/wav", ct)

    def test_index_html_and_static_assets_served(self) -> None:
        status, _, raw = self._get("/")
        self.assertEqual(status, 200)
        self.assertIn("SIM BT Monitor", raw.decode("utf-8"))

        for asset in ("/static/style.css", "/static/app.js"):
            st, _, body = self._get(asset)
            self.assertEqual(st, 200)
            self.assertGreater(len(body), 100)

    def test_symlink_install_web_and_sounds_dirs(self) -> None:
        sym_web = self.log_dir / "sym_web"
        sym_web.mkdir()
        for fname in ("index.html", "style.css", "app.js"):
            (sym_web / fname).symlink_to(PKG_DIR / "web_monitor" / fname)

        sym_sounds = self.log_dir / "sym_sounds"
        sym_sounds.mkdir()
        src_wav = PKG_DIR / "sounds" / "compiled" / "interaction_success.wav"
        if src_wav.is_file():
            (sym_sounds / src_wav.name).symlink_to(src_wav)

        app2 = bt_monitor_web.create_app(
            mode="replay",
            log_dir=self.log_dir,
            web_dir=sym_web,
            sounds_dir=sym_sounds,
            bridge=None,
        )
        port2 = find_free_port()
        server2 = uvicorn.Server(uvicorn.Config(app2, host="127.0.0.1", port=port2, log_level="error"))
        th2 = threading.Thread(target=server2.run, daemon=True)
        th2.start()
        try:
            for _ in range(50):
                try:
                    with urllib.request.urlopen(f"http://127.0.0.1:{port2}/api/info", timeout=1):
                        break
                except Exception:
                    time.sleep(0.05)
            for path in ("/static/style.css", "/static/app.js"):
                with urllib.request.urlopen(f"http://127.0.0.1:{port2}{path}", timeout=2) as resp:
                    self.assertEqual(resp.status, 200)
            if src_wav.is_file():
                with urllib.request.urlopen(
                    f"http://127.0.0.1:{port2}/api/sounds/{src_wav.name}", timeout=2
                ) as resp:
                    self.assertEqual(resp.status, 200)
        finally:
            server2.should_exit = True
            th2.join(timeout=3.0)


if __name__ == "__main__":
    unittest.main()
