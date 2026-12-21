#!/usr/bin/env python3
"""Offline compiler for Sonic Pi (.sonic-pi) scripts to WAV/MP3 audio files.

Boots an isolated dummy JACK server (so PulseAudio/ALSA hardware is never
touched) and a headless Sonic Pi Ruby server, triggers each script while
recording internally over OSC, saves the raw WAV, then trims leading/trailing
silence and peak-normalizes the output using ffmpeg.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import queue
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, List, Optional, Tuple


SONIC_PI_SERVER_RB = "/usr/lib/sonic-pi/app/server/ruby/bin/sonic-pi-server.rb"


def _osc_pad(data: bytes) -> bytes:
    pad_len = (4 - (len(data) % 4)) % 4
    return data + (b"\x00" * pad_len)


def _osc_str(value: str) -> bytes:
    return _osc_pad(value.encode("utf-8") + b"\x00")


def encode_osc_message(address: str, *args: Any) -> bytes:
    """Minimal OSC 1.0 message encoder supporting str, int, float."""
    type_tags = ","
    payload = bytearray()
    for arg in args:
        if isinstance(arg, str):
            type_tags += "s"
            payload.extend(_osc_str(arg))
        elif isinstance(arg, bool):
            type_tags += "i"
            payload.extend(struct.pack(">i", 1 if arg else 0))
        elif isinstance(arg, int):
            type_tags += "i"
            payload.extend(struct.pack(">i", arg))
        elif isinstance(arg, float):
            type_tags += "f"
            payload.extend(struct.pack(">f", arg))
        else:
            raise TypeError(f"Unsupported OSC arg type: {type(arg)!r}")
    return _osc_str(address) + _osc_str(type_tags) + bytes(payload)


def decode_osc_address(data: bytes) -> Optional[str]:
    """Extract the OSC address string from a raw UDP packet."""
    if not data or data.startswith(b"#bundle"):
        return None
    null_idx = data.find(b"\x00")
    if null_idx <= 0:
        return None
    return data[:null_idx].decode("utf-8", errors="replace")


def find_free_udp_ports(count: int) -> List[int]:
    """Reserve `count` distinct free ephemeral UDP ports and return their numbers."""
    sockets: List[socket.socket] = []
    ports: List[int] = []
    try:
        for _ in range(count):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
            sockets.append(sock)
            ports.append(port)
        return ports
    finally:
        for sock in sockets:
            sock.close()


def parse_duration_hint(script_path: Path, default_sec: float = 2.0) -> float:
    text = script_path.read_text(encoding="utf-8")
    match = re.search(r"#\s*duration_sec\s*:\s*([0-9]+(?:\.[0-9]+)?)", text)
    if match:
        return float(match.group(1))
    return default_sec


def is_jackd_running() -> bool:
    result = subprocess.run(
        ["pgrep", "-x", "jackd"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    return result.returncode == 0


def post_process_audio(
    raw_wav: Path,
    output_path: Path,
    audio_format: str,
) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    # Trim leading/trailing silence gently and peak-limit without distortion.
    audio_filter = (
        "silenceremove=start_periods=1:start_duration=0.01:start_threshold=-55dB,"
        "areverse,"
        "silenceremove=start_periods=1:start_duration=0.05:start_threshold=-55dB,"
        "areverse,"
        "alimiter=limit=0.89:attack=2:release=50"
    )
    cmd = [
        "ffmpeg",
        "-y",
        "-hide_banner",
        "-loglevel",
        "error",
        "-i",
        str(raw_wav),
        "-af",
        audio_filter,
        "-ar",
        "44100",
        "-ac",
        "2",
    ]
    if audio_format == "wav":
        cmd.extend(["-c:a", "pcm_s16le", str(output_path)])
    elif audio_format == "mp3":
        cmd.extend(["-c:a", "libmp3lame", "-q:a", "2", str(output_path)])
    else:
        raise ValueError(f"Unsupported audio format: {audio_format}")

    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(
            f"ffmpeg failed for {raw_wav} -> {output_path}: {proc.stderr.strip()}"
        )


def wait_for_osc_address(
    osc_queue: "queue.Queue[str]",
    target: str,
    timeout_sec: float,
) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        remaining = max(0.05, deadline - time.monotonic())
        try:
            addr = osc_queue.get(timeout=remaining)
            if addr == target:
                return True
        except queue.Empty:
            return False
    return False


def clear_queue(osc_queue: "queue.Queue[str]") -> None:
    while True:
        try:
            osc_queue.get_nowait()
        except queue.Empty:
            break


def terminate_process(proc: Optional[subprocess.Popen], name: str) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        print(f"[compile_sonic_pi] Killing {name} (pid={proc.pid})", file=sys.stderr)
        proc.kill()
        proc.wait(timeout=3.0)


def compile_scripts(
    scripts: List[Path],
    output_dir: Path,
    audio_format: str,
    tail_sec: float,
    keep_raw: bool,
) -> int:
    for tool in ("ruby", "jackd", "ffmpeg"):
        if shutil.which(tool) is None:
            print(f"[compile_sonic_pi] Missing required tool: {tool}", file=sys.stderr)
            return 2
    if not Path(SONIC_PI_SERVER_RB).is_file():
        print(
            f"[compile_sonic_pi] Sonic Pi server not found at {SONIC_PI_SERVER_RB}",
            file=sys.stderr,
        )
        return 2

    output_dir.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path(tempfile.mkdtemp(prefix="sonic_pi_compile_"))

    jack_proc: Optional[subprocess.Popen] = None
    sp_proc: Optional[subprocess.Popen] = None
    gui_sock: Optional[socket.socket] = None
    send_sock: Optional[socket.socket] = None
    stop_event = threading.Event()
    osc_queue: "queue.Queue[str]" = queue.Queue()

    try:
        # Allocate 8 distinct UDP ports matching sonic-pi-server.rb ARGV[1..9].
        # scsynth_send_port MUST equal scsynth_port when there is no relay.
        ports = find_free_udp_ports(8)
        (
            server_port,
            gui_port,
            scsynth_port,
            osc_cues_port,
            erlang_port,
            osc_midi_out_port,
            osc_midi_in_port,
            websocket_port,
        ) = ports
        scsynth_send_port = scsynth_port

        # Bind GUI UDP listener BEFORE starting sonic-pi-server.rb.
        gui_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        gui_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        gui_sock.bind(("127.0.0.1", gui_port))
        gui_sock.settimeout(0.25)

        def listener_loop() -> None:
            assert gui_sock is not None
            while not stop_event.is_set():
                try:
                    data, _ = gui_sock.recvfrom(65536)
                except socket.timeout:
                    continue
                except OSError:
                    break
                addr = decode_osc_address(data)
                if addr is not None:
                    osc_queue.put(addr)

        if not is_jackd_running():
            print("[compile_sonic_pi] Starting isolated dummy jackd...")
            jack_proc = subprocess.Popen(
                ["jackd", "-d", "dummy", "-r", "44100", "-p", "1024"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )
            time.sleep(1.0)
            if jack_proc.poll() is not None:
                out = jack_proc.stdout.read() if jack_proc.stdout else ""
                raise RuntimeError(f"Failed to start dummy jackd:\n{out}")

        print("[compile_sonic_pi] Booting headless Sonic Pi server...")
        sp_cmd = [
            "ruby",
            SONIC_PI_SERVER_RB,
            "-u",
            str(server_port),
            str(gui_port),
            str(scsynth_port),
            str(scsynth_send_port),
            str(osc_cues_port),
            str(erlang_port),
            str(osc_midi_out_port),
            str(osc_midi_in_port),
            str(websocket_port),
        ]
        # Note: sonic-pi-server.rb checks port availability by binding each port,
        # including gui_port? Wait - it does NOT check gui_port, only server_port
        # and scsynth/osc/erlang/midi/websocket! So holding gui_sock is safe.
        sp_proc = subprocess.Popen(
            sp_cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )

        booted = False
        boot_lines: List[str] = []
        assert sp_proc.stdout is not None
        boot_deadline = time.monotonic() + 60.0
        while time.monotonic() < boot_deadline:
            line = sp_proc.stdout.readline()
            if not line:
                if sp_proc.poll() is not None:
                    break
                time.sleep(0.05)
                continue
            boot_lines.append(line.rstrip())
            if "Sonic Pi Server successfully booted." in line:
                booted = True
                break
        if not booted:
            tail = "\n".join(boot_lines[-40:])
            raise RuntimeError(f"Sonic Pi server failed to boot:\n{tail}")

        # Drain server stdout in background so the pipe never blocks.
        def drain_stdout() -> None:
            assert sp_proc is not None and sp_proc.stdout is not None
            for line in sp_proc.stdout:
                if stop_event.is_set():
                    break
                if "error" in line.lower() or "syntax" in line.lower():
                    print(f"  [sonic-pi] {line.rstrip()}", file=sys.stderr)

        drain_thread = threading.Thread(target=drain_stdout, daemon=True)
        drain_thread.start()

        listener_thread = threading.Thread(target=listener_loop, daemon=True)
        listener_thread.start()

        send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        target_addr: Tuple[str, int] = ("127.0.0.1", server_port)

        def send_osc(address: str, *args: Any) -> None:
            assert send_sock is not None
            send_sock.sendto(encode_osc_message(address, *args), target_addr)

        # Warm up audio engine and JIT-load recorder/synth subsystem.
        time.sleep(1.0)
        send_osc("/run-code", "compile_sonic_pi", "use_synth :sine; play :c4, amp: 0.0, release: 0.05; sleep 0.1")
        wait_for_osc_address(osc_queue, "/runs/all-completed", timeout_sec=3.0)
        time.sleep(0.5)

        gui_id = "compile_sonic_pi"
        for script_path in scripts:
            code = script_path.read_text(encoding="utf-8")
            duration_hint = parse_duration_hint(script_path)
            raw_wav = tmp_dir / f"{script_path.stem}_raw.wav"
            out_file = output_dir / f"{script_path.stem}.{audio_format}"

            print(
                f"[compile_sonic_pi] Rendering {script_path.name} "
                f"(hint={duration_hint:.2f}s) -> {out_file.name}"
            )
            clear_queue(osc_queue)

            send_osc("/start-recording", gui_id)
            time.sleep(0.15)
            send_osc("/run-code", gui_id, code)

            completed = wait_for_osc_address(
                osc_queue,
                "/runs/all-completed",
                timeout_sec=duration_hint + 3.0,
            )
            if not completed:
                print(
                    f"  [warn] Timed out waiting for /runs/all-completed on "
                    f"{script_path.name}; continuing after duration hint.",
                    file=sys.stderr,
                )
            time.sleep(tail_sec)
            send_osc("/stop-recording", gui_id)
            time.sleep(0.25)
            send_osc("/save-recording", gui_id, str(raw_wav))

            wait_deadline = time.monotonic() + 10.0
            last_size = -1
            stable_ticks = 0
            while time.monotonic() < wait_deadline:
                if raw_wav.is_file():
                    sz = raw_wav.stat().st_size
                    if sz > 44 and sz == last_size:
                        stable_ticks += 1
                        if stable_ticks >= 3:
                            break
                    else:
                        stable_ticks = 0
                        last_size = sz
                time.sleep(0.1)

            if not raw_wav.is_file() or raw_wav.stat().st_size <= 44:
                raise RuntimeError(
                    f"Sonic Pi failed to record WAV for {script_path.name} at {raw_wav}"
                )

            post_process_audio(raw_wav, out_file, audio_format)
            if out_file.stat().st_size <= 256:
                raise RuntimeError(
                    f"Compiled audio for {script_path.name} is unexpectedly empty "
                    f"({out_file.stat().st_size} bytes); check Sonic Pi script output."
                )
            if keep_raw:
                shutil.copy2(raw_wav, output_dir / f"{script_path.stem}_raw.wav")
            print(f"  [ok] {out_file} ({out_file.stat().st_size} bytes)")

        send_osc("/exit", gui_id)
        time.sleep(0.4)
        return 0
    finally:
        stop_event.set()
        if send_sock is not None:
            send_sock.close()
        if gui_sock is not None:
            gui_sock.close()
        terminate_process(sp_proc, "sonic-pi-server")
        # Ensure any child scsynth spawned by sonic-pi-server in its session exits.
        if sp_proc is not None:
            try:
                os.killpg(sp_proc.pid, 15)
            except ProcessLookupError:
                pass
        terminate_process(jack_proc, "jackd")
        if jack_proc is not None:
            try:
                os.killpg(jack_proc.pid, 15)
            except ProcessLookupError:
                pass
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    pkg_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(
        description="Compile Sonic Pi (.sonic-pi) scripts into WAV/MP3 files."
    )
    parser.add_argument(
        "--src-dir",
        type=Path,
        default=pkg_root / "sounds" / "src",
        help="Directory containing .sonic-pi source files.",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=pkg_root / "sounds" / "compiled",
        help="Output directory for compiled audio files.",
    )
    parser.add_argument(
        "--format",
        choices=("wav", "mp3"),
        default="wav",
        help="Target output audio format (default: wav).",
    )
    parser.add_argument(
        "--files",
        nargs="*",
        default=None,
        help="Optional subset of script names or paths to compile.",
    )
    parser.add_argument(
        "--tail-sec",
        type=float,
        default=0.45,
        help="Extra recording tail in seconds after /runs/all-completed.",
    )
    parser.add_argument(
        "--keep-raw",
        action="store_true",
        help="Keep raw pre-trimmed Sonic Pi WAV recordings in out-dir.",
    )
    args = parser.parse_args()

    if args.files:
        scripts = []
        for item in args.files:
            candidate = Path(item)
            if not candidate.is_file():
                candidate = args.src_dir / item
            if not candidate.is_file():
                print(f"[compile_sonic_pi] File not found: {item}", file=sys.stderr)
                return 2
            scripts.append(candidate)
    else:
        scripts = sorted(args.src_dir.glob("*.sonic-pi"))

    if not scripts:
        print(f"[compile_sonic_pi] No .sonic-pi files found in {args.src_dir}", file=sys.stderr)
        return 1

    return compile_scripts(
        scripts=scripts,
        output_dir=args.out_dir,
        audio_format=args.format,
        tail_sec=args.tail_sec,
        keep_raw=args.keep_raw,
    )


if __name__ == "__main__":
    sys.exit(main())
