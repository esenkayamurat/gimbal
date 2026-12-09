"""Yer istasyonunun çekirdeği: telemetri alımı, komutlar, CSV kaydı, otomatik test."""
from __future__ import annotations

import csv
import math
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import protocol as p

_DECIMATE = 10  # 250 Hz telemetri -> 25 Hz canlı grafik (Pi 1'i yormamak için)
_HISTORY = 500
_CSV_FLUSH_ROWS = 250
_CSV_HEADER = [
    "time_ms", "phase", "mode", "flags", "platform_roll", "platform_pitch", "base_roll", "base_pitch",
    "ref_roll", "ref_pitch", "cmd_roll", "cmd_pitch", "loop_us", "alt_roll", "alt_pitch", "filter_madgwick",
    "comp_cycles", "madgwick_cycles",
]
_TEST_PHASES = (("KAPALI", "off"), ("FB", "fb"), ("FB+FF", "ff"))
_MIN_PHASE_S = 1.0
_MAX_PHASE_S = 120.0


class Station:
    def __init__(self, source, log_dir: Path) -> None:
        self._source = source
        self.log_dir = Path(log_dir)
        self._parser = p.Parser()
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._running = threading.Event()
        self._thread: threading.Thread | None = None

        self._samples: deque = deque(maxlen=_HISTORY)
        self._received = 0
        self._rate_marks: deque = deque()
        self._last_frame_time = 0.0
        self._latest: p.Telemetry | None = None

        self._seq = 0
        self._pending: dict[int, list] = {}

        self._csv_file = None
        self._csv_writer = None
        self._csv_rows = 0
        self._recording_name: str | None = None
        self._phase = ""

        self._test_thread: threading.Thread | None = None
        self._test_cancel = threading.Event()
        self._test_error: str | None = None
        self._test_results: list[dict] | None = None
        self._test_stats: dict[str, list] = {}
        self._test_phase_start: int | None = None
        self._test_settle_ms = 0

    # ---- yaşam döngüsü ----
    def start(self) -> None:
        self._running.set()
        self._thread = threading.Thread(target=self._run, name="station-rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.cancel_test()
        if self._test_thread:
            self._test_thread.join(timeout=3)
        self._running.clear()
        if self._thread:
            self._thread.join(timeout=2)
        self.stop_recording()
        self._source.close()

    def _run(self) -> None:
        while self._running.is_set():
            data = self._source.read()
            if data:
                for frame in self._parser.feed(data):
                    self._handle_frame(frame)

    def _handle_frame(self, frame: p.Frame) -> None:
        now = time.monotonic()
        with self._lock:
            self._last_frame_time = now
            if frame.type == p.TYPE_ACK:
                self._resolve_ack(frame)
            elif frame.type == p.TYPE_TELEMETRY and len(frame.payload) == p.TELEMETRY_SIZE:
                self._handle_telemetry(p.decode_telemetry(frame.payload), now)

    def _handle_telemetry(self, t: p.Telemetry, now: float) -> None:
        self._received += 1
        self._latest = t
        self._rate_marks.append(now)
        while self._rate_marks and now - self._rate_marks[0] > 1.0:
            self._rate_marks.popleft()
        if self._received % _DECIMATE == 0:
            self._samples.append((self._received, t))
        if self._csv_writer:
            self._write_row(t)
        self._update_test_stats(t)

    def _write_row(self, t: p.Telemetry) -> None:
        self._csv_writer.writerow([
            t.time_ms, self._phase, t.mode, t.flags, t.platform_roll, t.platform_pitch, t.base_roll,
            t.base_pitch, t.ref_roll, t.ref_pitch, t.cmd_roll, t.cmd_pitch, t.loop_us, t.alt_roll, t.alt_pitch,
            int(bool(t.flags & p.FLAG_FILTER_MADGWICK)), t.comp_cycles, t.madgwick_cycles,
        ])
        self._csv_rows += 1
        if self._csv_rows % _CSV_FLUSH_ROWS == 0:
            self._csv_file.flush()

    # ---- komutlar ----
    def send_command(self, payload: bytes, timeout: float = 1.0) -> str:
        """Komutu gönderir, onayı bekler: 'ok', 'rejected', 'timeout' veya 'disconnected'."""
        event = threading.Event()
        with self._send_lock:
            with self._lock:
                seq = self._seq
                self._seq = (self._seq + 1) & 0xFFFF
                slot = [event, "timeout"]
                self._pending[seq] = slot
            try:
                self._source.write(p.encode(p.TYPE_COMMAND, seq, payload))
            except ConnectionError:
                with self._lock:
                    self._pending.pop(seq, None)
                return "disconnected"
        event.wait(timeout)
        with self._lock:
            self._pending.pop(seq, None)
        return slot[1]

    def _resolve_ack(self, frame: p.Frame) -> None:
        if len(frame.payload) != p.ACK_SIZE:
            return
        ack = p.decode_ack(frame.payload)
        slot = self._pending.get(ack.command_seq)
        if slot:
            slot[1] = "ok" if ack.status == p.STATUS_OK else "rejected"
            slot[0].set()

    # ---- kayıt ----
    def start_recording(self, prefix: str = "kayit") -> str:
        with self._lock:
            self._close_csv()
            self.log_dir.mkdir(parents=True, exist_ok=True)
            base = f"{prefix}_{datetime.now():%Y%m%d_%H%M%S}"
            path = self.log_dir / f"{base}.csv"
            index = 1
            while path.exists():
                path = self.log_dir / f"{base}_{index}.csv"
                index += 1
            self._csv_file = open(path, "w", newline="", encoding="utf-8")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow(_CSV_HEADER)
            self._csv_rows = 0
            self._recording_name = path.name
            return path.name

    def stop_recording(self) -> None:
        with self._lock:
            self._close_csv()

    def _close_csv(self) -> None:
        if self._csv_file:
            self._csv_file.close()
        self._csv_file = None
        self._csv_writer = None
        self._recording_name = None

    def list_logs(self) -> list[dict]:
        if not self.log_dir.exists():
            return []
        files = sorted(self.log_dir.glob("*.csv"), key=lambda f: f.stat().st_mtime, reverse=True)
        return [{"name": f.name, "size": f.stat().st_size} for f in files]

    # ---- otomatik test ----
    def start_test(self, amp_deg: float, freq_hz: float, phase_s: float = 10.0, settle_s: float = 3.0,
                   clock_scale: float = 1.0) -> bool:
        """KAPALI -> FB -> FB+FF evrelerini aynı sarsıntıda koşturur ve kaydeder."""
        shake = p.cmd_shake(amp_deg, freq_hz)
        if not _MIN_PHASE_S <= phase_s <= _MAX_PHASE_S:
            raise ValueError(f"evre suresi {_MIN_PHASE_S} ile {_MAX_PHASE_S} sn arasinda olmali")
        if self.test_running():
            return False
        self._test_cancel.clear()
        self._test_error = None
        with self._lock:
            self._test_results = None
            self._test_stats = {}
        self._test_settle_ms = int(settle_s * 1000)
        self._test_thread = threading.Thread(
            target=self._run_test, args=(shake, phase_s / clock_scale), name="station-test", daemon=True
        )
        self._test_thread.start()
        return True

    def test_running(self) -> bool:
        return bool(self._test_thread and self._test_thread.is_alive())

    def cancel_test(self) -> None:
        self._test_cancel.set()

    def _run_test(self, shake: bytes, phase_s: float) -> None:
        self.start_recording("test")
        try:
            self._require_ok(self.send_command(shake))
            for label, mode in _TEST_PHASES:
                self._require_ok(self.send_command(p.cmd_mode(mode)))
                with self._lock:
                    self._phase = label
                    self._test_stats[label] = [0.0, 0.0, 0]
                    self._test_phase_start = None
                if self._test_cancel.wait(phase_s):
                    self._test_error = "iptal edildi"
                    return
            with self._lock:
                self._test_results = self._summarize_test()
        except ConnectionError as exc:
            self._test_error = str(exc)
        finally:
            with self._lock:
                self._phase = ""
                self._test_phase_start = None
            self.stop_recording()
            self.send_command(p.cmd_mode("park"))

    @staticmethod
    def _require_ok(status: str) -> None:
        if status != "ok":
            raise ConnectionError(f"komut basarisiz: {status}")

    def _update_test_stats(self, t: p.Telemetry) -> None:
        stats = self._test_stats.get(self._phase)
        if stats is None:
            return
        if self._test_phase_start is None:
            self._test_phase_start = t.time_ms
        if t.time_ms - self._test_phase_start >= self._test_settle_ms:
            stats[0] += (t.platform_roll - t.ref_roll) ** 2
            stats[1] += t.base_roll ** 2
            stats[2] += 1

    def _summarize_test(self) -> list[dict]:
        results = []
        for label, (err, base, n) in self._test_stats.items():
            results.append({
                "phase": label,
                "platform_rms": round(math.sqrt(err / n), 3) if n else None,
                "base_rms": round(math.sqrt(base / n), 3) if n else None,
                "samples": n,
            })
        return results

    # ---- arayüz için durum ----
    def samples_since(self, cursor: int) -> tuple[list[dict], int]:
        with self._lock:
            fresh = [item for item in self._samples if item[0] > cursor]
        if not fresh:
            return [], cursor
        return [_sample_json(t) for _, t in fresh], fresh[-1][0]

    def status(self) -> dict:
        with self._lock:
            latest = self._latest
            connected = time.monotonic() - self._last_frame_time < 1.0 if self._last_frame_time else False
            return {
                "connected": connected,
                "rate_hz": len(self._rate_marks),
                "received": self._received,
                "lost": self._parser.lost_frames,
                "crc_errors": self._parser.crc_errors,
                "mode": p.MODE_NAMES.get(latest.mode, "?") if latest else None,
                "loop_us": latest.loop_us if latest else None,
                "filter": ("madgwick" if latest.flags & p.FLAG_FILTER_MADGWICK else "complementary") if latest else None,
                "filter_cycles": [latest.comp_cycles, latest.madgwick_cycles] if latest else None,
                "flags": [name for bit, name in p.FLAG_NAMES.items() if latest.flags & bit] if latest else [],
                "recording": self._recording_name,
                "phase": self._phase,
                "test_running": self.test_running(),
                "test_results": self._test_results,
                "test_error": self._test_error,
            }


def _sample_json(t: p.Telemetry) -> dict:
    return {
        "t": t.time_ms, "pr": t.platform_roll, "pp": t.platform_pitch, "br": t.base_roll, "bp": t.base_pitch,
        "rr": t.ref_roll, "rp": t.ref_pitch, "cr": t.cmd_roll, "cp": t.cmd_pitch,
    }
