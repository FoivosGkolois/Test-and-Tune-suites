from __future__ import annotations

import atexit
import json
import os
import queue
import statistics
import tempfile
import threading
import time
import zipfile
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable, Mapping


def _now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def _parse_kv_line(line: str) -> dict[str, Any]:
    parts = [part.strip() for part in line.split(",")]
    result: dict[str, Any] = {"prefix": parts[0] if parts else ""}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        key = key.strip()
        value = value.strip()
        if not key:
            continue
        lowered = value.lower()
        if lowered in {"true", "false"}:
            result[key] = lowered == "true"
            continue
        try:
            result[key] = int(value)
            continue
        except ValueError:
            pass
        try:
            result[key] = float(value)
            continue
        except ValueError:
            pass
        result[key] = value
    return result


class EvidenceCollector:
    """Thread-safe evidence sink and single-ZIP session packager."""

    def __init__(self, master_root: Path) -> None:
        self.master_root = master_root.resolve()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_id = f"{stamp}_full_runtime_observability"
        self.output_dir = self.master_root / "diagnostic_logs" / self.session_id
        self.output_dir.mkdir(parents=True, exist_ok=False)
        self.zip_path = self.output_dir / f"{self.session_id}.zip"
        self.temp_dir = Path(tempfile.mkdtemp(prefix=self.session_id + "_"))
        self.started_monotonic = time.monotonic()
        self.started_iso = _now_iso()
        self._lock = threading.RLock()
        self._finalized = False

        self._files: dict[str, Any] = {}
        for name in (
            "raw_serial.jsonl",
            "firmware_debug.jsonl",
            "pc_metrics.jsonl",
            "events.jsonl",
            "commands.jsonl",
            "sensor_transitions.jsonl",
        ):
            self._files[name] = (self.temp_dir / name).open("a", encoding="utf-8", buffering=1)

        self.firmware_debug: deque[dict[str, Any]] = deque(maxlen=5000)
        self.pc_metrics: deque[dict[str, Any]] = deque(maxlen=5000)
        self.commands: deque[dict[str, Any]] = deque(maxlen=5000)
        self.events: deque[dict[str, Any]] = deque(maxlen=5000)
        self.sensor_transitions: deque[dict[str, Any]] = deque(maxlen=1000)
        self.latest: dict[str, Any] = {}

        self.rx_line_times: deque[float] = deque(maxlen=500)
        self.tx_line_times: deque[float] = deque(maxlen=500)
        self.parser_error_count = 0
        self.unknown_line_count = 0
        self.max_rx_gap_ms = 0.0
        self.runtime_process_us_max = 0.0
        self.gui_lag_ms_max = 0.0
        self.event_queue_depth_max = 0
        self.recorder_queue_depth_max = 0
        self.recorder_enqueue_us_max = 0.0
        self.recorder_write_us_max = 0.0
        self._last_sensor_state: dict[str, bool | None] = {
            "imu_thigh_ready": None,
            "imu_shank_ready": None,
            "motor_encoder_ready": None,
            "knee_angle_ready": None,
        }
        atexit.register(self.finalize)

    def _elapsed(self) -> float:
        return time.monotonic() - self.started_monotonic

    def _write_jsonl(self, filename: str, payload: Mapping[str, Any]) -> None:
        record = {"elapsed_s": round(self._elapsed(), 6), "time_iso": _now_iso(), **dict(payload)}
        with self._lock:
            if self._finalized:
                return
            handle = self._files.get(filename)
            if handle is not None and not handle.closed:
                handle.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")

    def record_raw(self, direction: str, line: str, *, classification: str = "", error: str = "", gap_ms: float = 0.0) -> None:
        now = time.monotonic()
        with self._lock:
            times = self.rx_line_times if direction == "RX" else self.tx_line_times
            times.append(now)
            if direction == "RX" and gap_ms > self.max_rx_gap_ms:
                self.max_rx_gap_ms = gap_ms
            if error:
                self.parser_error_count += 1
            if classification == "unknown":
                self.unknown_line_count += 1
        self._write_jsonl(
            "raw_serial.jsonl",
            {"direction": direction, "classification": classification, "gap_ms": round(gap_ms, 3), "error": error, "line": line},
        )

    def record_firmware_debug(self, fields: Mapping[str, Any]) -> None:
        record = {"elapsed_s": round(self._elapsed(), 6), **dict(fields)}
        with self._lock:
            self.firmware_debug.append(record)
            self.latest.update({f"fw_{key}": value for key, value in fields.items()})
        self._write_jsonl("firmware_debug.jsonl", fields)

    def record_pc_metric(self, fields: Mapping[str, Any]) -> None:
        record = {"elapsed_s": round(self._elapsed(), 6), **dict(fields)}
        with self._lock:
            self.pc_metrics.append(record)
            self.latest.update({f"pc_{key}": value for key, value in fields.items()})
            self.runtime_process_us_max = max(self.runtime_process_us_max, float(fields.get("runtime_process_us", 0.0) or 0.0))
            self.gui_lag_ms_max = max(self.gui_lag_ms_max, float(fields.get("gui_lag_ms", 0.0) or 0.0))
            self.event_queue_depth_max = max(self.event_queue_depth_max, int(fields.get("event_queue_depth", 0) or 0))
            self.recorder_queue_depth_max = max(self.recorder_queue_depth_max, int(fields.get("recorder_queue_depth", 0) or 0))
        self._write_jsonl("pc_metrics.jsonl", fields)

    def record_event(self, kind: str, message: str, **details: Any) -> None:
        payload = {"kind": kind, "message": message, **details}
        record = {"elapsed_s": round(self._elapsed(), 6), **payload}
        with self._lock:
            self.events.append(record)
        self._write_jsonl("events.jsonl", payload)

    def record_command(self, source: str, line: str, duration_us: float, success: bool, error: str = "") -> None:
        payload = {
            "source": source,
            "line": line,
            "duration_us": round(float(duration_us), 3),
            "success": bool(success),
            "error": error,
        }
        record = {"elapsed_s": round(self._elapsed(), 6), **payload}
        with self._lock:
            self.commands.append(record)
        self._write_jsonl("commands.jsonl", payload)

    def note_recorder_enqueue(self, duration_us: float, queue_depth: int) -> None:
        with self._lock:
            self.recorder_enqueue_us_max = max(self.recorder_enqueue_us_max, float(duration_us))
            self.recorder_queue_depth_max = max(self.recorder_queue_depth_max, int(queue_depth))

    def note_recorder_write(self, duration_us: float) -> None:
        with self._lock:
            self.recorder_write_us_max = max(self.recorder_write_us_max, float(duration_us))

    def detect_sensor_transitions(self, frame: Mapping[str, Any]) -> None:
        for name in tuple(self._last_sensor_state):
            if name not in frame:
                continue
            current = bool(frame.get(name))
            previous = self._last_sensor_state[name]
            self._last_sensor_state[name] = current
            if previous is None or previous == current:
                continue
            payload = {
                "sensor": name,
                "from": previous,
                "to": current,
                "sample_index": frame.get("sample_index"),
                "motor_state": frame.get("motor_state"),
                "motor_enable_request": frame.get("motor_driver_enable_request"),
                "recording_active": self.latest.get("pc_recording_active"),
            }
            record = {"elapsed_s": round(self._elapsed(), 6), **payload}
            with self._lock:
                self.sensor_transitions.append(record)
            self._write_jsonl("sensor_transitions.jsonl", payload)
            self.record_event("sensor_transition", f"{name}: {int(previous)} -> {int(current)}", **payload)

    def mark_phase(self, name: str) -> None:
        self.record_event("operator_phase", name)

    def live_snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            def rate(times: Iterable[float]) -> float:
                values = list(times)
                if len(values) < 2:
                    return 0.0
                elapsed = values[-1] - values[0]
                return 0.0 if elapsed <= 0 else (len(values) - 1) / elapsed

            snapshot = dict(self.latest)
            snapshot.update(
                {
                    "rx_rate_hz": round(rate(self.rx_line_times), 1),
                    "tx_rate_hz": round(rate(self.tx_line_times), 1),
                    "parser_errors": self.parser_error_count,
                    "unknown_lines": self.unknown_line_count,
                    "max_rx_gap_ms": round(self.max_rx_gap_ms, 1),
                    "runtime_process_us_max": round(self.runtime_process_us_max, 1),
                    "gui_lag_ms_max": round(self.gui_lag_ms_max, 1),
                    "event_queue_depth_max": self.event_queue_depth_max,
                    "recorder_queue_depth_max": self.recorder_queue_depth_max,
                    "recorder_enqueue_us_max": round(self.recorder_enqueue_us_max, 1),
                    "recorder_write_us_max": round(self.recorder_write_us_max, 1),
                    "sensor_drop_count": sum(1 for item in self.sensor_transitions if item.get("to") is False),
                    "elapsed_s": round(now - self.started_monotonic, 1),
                    "output_zip": str(self.zip_path),
                }
            )
            return snapshot

    def _nearest_debug(self, elapsed_s: float, window_s: float = 2.0) -> list[dict[str, Any]]:
        return [item for item in self.firmware_debug if abs(float(item.get("elapsed_s", 0.0)) - elapsed_s) <= window_s]

    def _near_pc_metrics(self, elapsed_s: float, window_s: float = 2.0) -> list[dict[str, Any]]:
        return [item for item in self.pc_metrics if abs(float(item.get("elapsed_s", 0.0)) - elapsed_s) <= window_s]

    def _near_commands(self, elapsed_s: float, window_s: float = 2.0) -> list[dict[str, Any]]:
        return [item for item in self.commands if abs(float(item.get("elapsed_s", 0.0)) - elapsed_s) <= window_s]

    def build_findings(self) -> list[dict[str, str]]:
        findings: list[dict[str, str]] = []
        drops = [item for item in self.sensor_transitions if item.get("to") is False]

        if not drops:
            findings.append(
                {
                    "severity": "INFO",
                    "title": "No sensor drop observed",
                    "evidence": "The observed session did not reproduce an I2C readiness transition to false.",
                    "action": "Repeat with explicit phases: connected idle, system running, recording, live plots, settings push, and bench-only motor-enable attempt.",
                }
            )

        for drop in drops:
            t = float(drop.get("elapsed_s", 0.0))
            sensor = str(drop.get("sensor"))
            debug = self._nearest_debug(t)
            pc = self._near_pc_metrics(t)
            commands = self._near_commands(t)
            if debug:
                latest = min(debug, key=lambda item: abs(float(item.get("elapsed_s", 0.0)) - t))
                fw_field = {
                    "imu_thigh_ready": "thigh_ok",
                    "imu_shank_ready": "shank_ok",
                    "motor_encoder_ready": "as5600_ok",
                    "knee_angle_ready": None,
                }.get(sensor)
                if fw_field and bool(latest.get(fw_field, False)):
                    findings.append(
                        {
                            "severity": "HIGH",
                            "title": f"State propagation conflict for {sensor}",
                            "evidence": f"PC/TELEM readiness became false near {t:.2f}s while firmware raw diagnostic {fw_field}=1.",
                            "action": "In the test branch, make firmware latched sensor state the only readiness source and remove PC-side reinterpretation/overwriting of this sensor state.",
                        }
                    )
                restarts = int(latest.get("wire1_restarts", 0) or 0)
                recoveries = int(latest.get("wire1_recovery_attempts", 0) or 0)
                if sensor in {"imu_thigh_ready", "imu_shank_ready", "knee_angle_ready"} and (restarts or recoveries):
                    findings.append(
                        {
                            "severity": "HIGH",
                            "title": "Wire1 recovery is temporally implicated",
                            "evidence": f"{sensor} dropped near {t:.2f}s with wire1_restarts={restarts}, recovery_attempts={recoveries}.",
                            "action": "Run an A/B test in the rescue branch with runtime Wire1 restart/recovery disabled while keeping the same GUI/runtime load. If the drop disappears, replace the recovery architecture rather than adding more retries.",
                        }
                    )
                sensor_us = float(latest.get("sensor_us", 0.0) or 0.0)
                debug_sensor_times = [float(item.get("sensor_us", 0.0) or 0.0) for item in self.firmware_debug if item.get("sensor_us") is not None]
                baseline = statistics.median(debug_sensor_times) if debug_sensor_times else 0.0
                if baseline > 0 and sensor_us > max(3000.0, baseline * 2.5):
                    findings.append(
                        {
                            "severity": "HIGH",
                            "title": "Firmware sensor-read latency spike",
                            "evidence": f"Sensor read duration near the drop was {sensor_us:.0f} us versus median {baseline:.0f} us.",
                            "action": "Instrument the exact I2C transaction inside the affected sensor service and isolate timeout/short-read behavior; PC-side removal is not the primary fix.",
                        }
                    )

            if pc:
                max_event_q = max(int(item.get("event_queue_depth", 0) or 0) for item in pc)
                max_gui_lag = max(float(item.get("gui_lag_ms", 0.0) or 0.0) for item in pc)
                max_rec_q = max(int(item.get("recorder_queue_depth", 0) or 0) for item in pc)
                if max_event_q >= 100 or max_gui_lag >= 250.0:
                    findings.append(
                        {
                            "severity": "HIGH",
                            "title": "GUI/event-consumer backlog correlates with sensor drop",
                            "evidence": f"Near {t:.2f}s event_queue_depth reached {max_event_q} and GUI lag {max_gui_lag:.0f} ms.",
                            "action": "Remove full RuntimeSnapshot construction from high-frequency event publication, coalesce snapshot events, and keep the GUI as a throttled read-only consumer.",
                        }
                    )
                if max_rec_q >= 512:
                    findings.append(
                        {
                            "severity": "HIGH",
                            "title": "Recorder backlog correlates with sensor drop",
                            "evidence": f"Recorder queue reached {max_rec_q} frames near {t:.2f}s.",
                            "action": "Move recording to a separate process or bounded raw-frame queue and remove all recorder callbacks from the serial-reader critical path.",
                        }
                    )

            if len(commands) >= 20:
                findings.append(
                    {
                        "severity": "HIGH",
                        "title": "Host command burst correlates with sensor drop",
                        "evidence": f"{len(commands)} host commands were emitted within ±2 s of the {sensor} drop.",
                        "action": "Consolidate host heartbeat/control traffic, suppress repeated identical commands, and make firmware command handling idempotent. Re-run before changing I2C code.",
                    }
                )

        if self.parser_error_count:
            findings.append(
                {
                    "severity": "MEDIUM",
                    "title": "Serial parser errors observed",
                    "evidence": f"Parser errors: {self.parser_error_count}; maximum raw RX gap: {self.max_rx_gap_ms:.1f} ms.",
                    "action": "Inspect raw_serial.jsonl around each parser error; distinguish malformed firmware output from partial/USB transport reads.",
                }
            )
        if self.recorder_queue_depth_max >= 512 or self.recorder_write_us_max >= 10000:
            findings.append(
                {
                    "severity": "MEDIUM",
                    "title": "Recorder path is under load",
                    "evidence": f"Max queue depth={self.recorder_queue_depth_max}, max write={self.recorder_write_us_max:.0f} us.",
                    "action": "Treat logger removal/isolation as justified only if sensor drops occur in recording phases and not in no-recording phases.",
                }
            )
        if self.event_queue_depth_max >= 100 or self.gui_lag_ms_max >= 250:
            findings.append(
                {
                    "severity": "MEDIUM",
                    "title": "GUI consumer cannot keep up",
                    "evidence": f"Max event queue={self.event_queue_depth_max}, max GUI lag={self.gui_lag_ms_max:.0f} ms.",
                    "action": "Coalesce GUI events and reduce snapshot copying before removing functional host-side modules.",
                }
            )

        # De-duplicate identical titles while preserving the strongest first occurrence.
        unique: list[dict[str, str]] = []
        seen: set[str] = set()
        for item in findings:
            if item["title"] in seen:
                continue
            seen.add(item["title"])
            unique.append(item)
        return unique

    def live_findings(self) -> list[dict[str, str]]:
        return self.build_findings()[:4]

    def _write_reports(self) -> None:
        snapshot = self.live_snapshot()
        findings = self.build_findings()
        manifest = {
            "suite": "full_runtime_observability",
            "session_id": self.session_id,
            "started_iso": self.started_iso,
            "finished_iso": _now_iso(),
            "master_root": str(self.master_root),
            "output_zip": str(self.zip_path),
        }
        (self.temp_dir / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        (self.temp_dir / "summary.txt").write_text(
            "\n".join(
                [
                    "FULL RUNTIME OBSERVABILITY SUMMARY",
                    f"Session: {self.session_id}",
                    f"Duration: {snapshot.get('elapsed_s')} s",
                    f"RX rate: {snapshot.get('rx_rate_hz')} Hz",
                    f"TX rate: {snapshot.get('tx_rate_hz')} Hz",
                    f"Parser errors: {snapshot.get('parser_errors')}",
                    f"Maximum RX gap: {snapshot.get('max_rx_gap_ms')} ms",
                    f"Sensor drops: {snapshot.get('sensor_drop_count')}",
                    f"Max GUI lag: {snapshot.get('gui_lag_ms_max')} ms",
                    f"Max event queue: {snapshot.get('event_queue_depth_max')}",
                    f"Max recorder queue: {snapshot.get('recorder_queue_depth_max')}",
                    f"Max recorder write: {snapshot.get('recorder_write_us_max')} us",
                ]
            )
            + "\n",
            encoding="utf-8",
        )
        report_lines = [
            "FULL RUNTIME OBSERVABILITY — EVIDENCE REPORT",
            "",
            "Interpretation rule: every code-change recommendation below is conditional on captured evidence.",
            "No production patch is automatically authorized by this report.",
            "",
        ]
        for index, item in enumerate(findings, 1):
            report_lines.extend(
                [
                    f"{index}. [{item['severity']}] {item['title']}",
                    f"Evidence: {item['evidence']}",
                    f"Evidence-based test-branch action: {item['action']}",
                    "",
                ]
            )
        (self.temp_dir / "evidence_report.txt").write_text("\n".join(report_lines), encoding="utf-8")

    def finalize(self) -> Path:
        with self._lock:
            if self._finalized:
                return self.zip_path
            self._finalized = True
            for handle in self._files.values():
                try:
                    handle.flush()
                except Exception:
                    pass
            self._write_reports()
            for handle in self._files.values():
                try:
                    handle.close()
                except Exception:
                    pass

            temp_zip = self.temp_dir / (self.zip_path.name + ".tmp")
            with zipfile.ZipFile(temp_zip, "w", compression=zipfile.ZIP_DEFLATED) as archive:
                for path in sorted(self.temp_dir.iterdir()):
                    if path == temp_zip or not path.is_file():
                        continue
                    archive.write(path, arcname=path.name)
            os.replace(temp_zip, self.zip_path)
            return self.zip_path


class ObservedSerialMcuTransport:
    """Drop-in serial transport that observes the same COM stream used by the GUI."""

    def __init__(self, port: str, baud: int, collector: EvidenceCollector, timeout_s: float = 1.0, write_timeout_s: float = 0.3) -> None:
        from computer.communication.transports import SerialMcuTransport

        self._inner = SerialMcuTransport(port, baud, timeout_s=timeout_s, write_timeout_s=write_timeout_s)
        self.collector = collector
        self._last_rx_monotonic: float | None = None

    def __enter__(self) -> "ObservedSerialMcuTransport":
        self._inner.__enter__()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self._inner.__exit__(exc_type, exc, tb)

    def close(self) -> None:
        self._inner.close()

    def frames(self):
        from shared.stm32_protocol import is_protocol_response_frame

        serial_connection = self._inner._serial
        parser = self._inner._parser
        if serial_connection is None:
            raise RuntimeError("Observed transport must be opened before frames()")
        while True:
            raw = serial_connection.readline()
            if not raw:
                continue
            now = time.monotonic()
            gap_ms = 0.0 if self._last_rx_monotonic is None else (now - self._last_rx_monotonic) * 1000.0
            self._last_rx_monotonic = now
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("DBG_OBS,"):
                fields = _parse_kv_line(line)
                self.collector.record_raw("RX", line, classification="DBG_OBS", gap_ms=gap_ms)
                self.collector.record_firmware_debug(fields)
                continue
            if line.startswith("DBG_EVT,"):
                fields = _parse_kv_line(line)
                self.collector.record_raw("RX", line, classification="DBG_EVT", gap_ms=gap_ms)
                self.collector.record_event("firmware_event", str(fields.get("kind", "DBG_EVT")), **fields)
                continue
            try:
                frame = parser.consume_line(line)
            except (RuntimeError, ValueError, UnicodeError) as exc:
                self.collector.record_raw("RX", line, classification="parse_error", error=f"{type(exc).__name__}: {exc}", gap_ms=gap_ms)
                continue
            if frame is None:
                self.collector.record_raw("RX", line, classification="unknown", gap_ms=gap_ms)
                continue
            classification = "protocol" if is_protocol_response_frame(frame) else "telemetry"
            self.collector.record_raw("RX", line, classification=classification, gap_ms=gap_ms)
            yield frame

    def send_command(self, command: Any) -> None:
        line = command.to_mcu_line().strip()
        started = time.perf_counter_ns()
        success = False
        error = ""
        try:
            self._inner.send_command(command)
            success = True
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
            raise
        finally:
            duration_us = (time.perf_counter_ns() - started) / 1000.0
            self.collector.record_raw("TX", line, classification="command", error=error)
            self.collector.record_command("transport", line, duration_us, success, error)


class ObservedTrialRecorder:
    def __init__(self, *args: Any, collector: EvidenceCollector, **kwargs: Any) -> None:
        from computer.pc_logger.trial_recorder import TrialRecorder

        self._inner = TrialRecorder(*args, **kwargs)
        self.collector = collector

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)

    def start_trial(self, **kwargs: Any):
        result = self._inner.start_trial(**kwargs)
        self.collector.record_event("recorder", "trial_started", trial_id=result.trial_id)
        return result

    def write_frame(self, frame: Mapping[str, Any], **kwargs: Any) -> None:
        started = time.perf_counter_ns()
        self._inner.write_frame(frame, **kwargs)
        duration_us = (time.perf_counter_ns() - started) / 1000.0
        write_queue = getattr(self._inner, "_write_queue", None)
        depth = write_queue.qsize() if write_queue is not None else 0
        self.collector.note_recorder_enqueue(duration_us, depth)

    def stop_trial(self, **kwargs: Any):
        result = self._inner.stop_trial(**kwargs)
        self.collector.record_event("recorder", "trial_stopped", stop_reason=kwargs.get("stop_reason", "manual_stop"))
        return result


class ObservedSystemRuntime:
    def __init__(self, config: Any, *, event_queue: Any, collector: EvidenceCollector, recorder: Any) -> None:
        from computer.runtime.system_runtime import SystemRuntime

        transport = ObservedSerialMcuTransport(config.serial_port, config.baud, collector)
        self._inner = SystemRuntime(config, event_queue=event_queue, transport=transport, recorder=recorder)
        self.collector = collector
        self._last_runtime_process_us = 0.0

        # Patch only this instance. Behavior still delegates to the original implementation.
        original_process = self._inner._process_mcu_frame_locked

        def observed_process(mcu: Mapping[str, Any]):
            started = time.perf_counter_ns()
            result = original_process(mcu)
            elapsed_us = (time.perf_counter_ns() - started) / 1000.0
            self._last_runtime_process_us = elapsed_us
            self.collector.detect_sensor_transitions(mcu)
            self.collector.record_pc_metric({"runtime_process_us": round(elapsed_us, 3)})
            return result

        self._inner._process_mcu_frame_locked = observed_process  # type: ignore[method-assign]

        original_publish = self._inner._publish_locked

        def observed_publish(kind: str, message: str) -> None:
            q_depth = self._inner.event_queue.qsize()
            self.collector.record_event("runtime_event", message, event_kind=kind, event_queue_depth=q_depth)
            original_publish(kind, message)

        self._inner._publish_locked = observed_publish  # type: ignore[method-assign]

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)

    def connect(self) -> None:
        self.collector.record_event("runtime", "connect_requested")
        self._inner.connect()
        self.collector.record_event("runtime", "connect_complete")

    def disconnect(self, *args: Any, **kwargs: Any) -> None:
        self.collector.record_event("runtime", "disconnect_requested")
        return self._inner.disconnect(*args, **kwargs)

    def start(self) -> None:
        self.collector.record_event("runtime", "system_start")
        return self._inner.start()

    def stop_system(self) -> None:
        self.collector.record_event("runtime", "system_stop")
        return self._inner.stop_system()

    def set_motor_enabled(self, enabled: bool) -> None:
        self.collector.record_event("runtime", "motor_enable_request", enabled=bool(enabled))
        return self._inner.set_motor_enabled(enabled)

    def start_trial(self):
        self.collector.record_event("runtime", "recording_start_request")
        return self._inner.start_trial()

    def stop_trial(self, *args: Any, **kwargs: Any):
        self.collector.record_event("runtime", "recording_stop_request")
        return self._inner.stop_trial(*args, **kwargs)


class ObservabilityWindow:
    def __init__(self, root: Any, app: Any, collector: EvidenceCollector) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.app = app
        self.collector = collector
        self.window = tk.Toplevel(root)
        self.window.title("Full Runtime Observability")
        self.window.geometry("1180x760")
        self.window.minsize(980, 650)
        self.window.protocol("WM_DELETE_WINDOW", self.window.withdraw)
        self._last_tick = time.monotonic()
        self._last_metric_emit = 0.0
        self.labels: dict[str, Any] = {}

        top = ttk.Frame(self.window, padding=8)
        top.pack(fill="both", expand=True)
        top.columnconfigure(0, weight=1)
        top.columnconfigure(1, weight=1)
        top.rowconfigure(2, weight=1)

        self._panel(top, "STM32 acquisition / recovery", 0, 0, (
            "fw_stage", "fw_loop_gap_us", "fw_max_loop_gap_us", "fw_sensor_us", "fw_max_sensor_us",
            "fw_thigh_ok", "fw_thigh_reason", "fw_shank_ok", "fw_shank_reason", "fw_as5600_ok", "fw_as5600_reason",
            "fw_wire1_restarts", "fw_wire1_recovery_attempts", "fw_wire1_recovery_success",
        ))
        self._panel(top, "Serial boundary / protocol", 0, 1, (
            "rx_rate_hz", "tx_rate_hz", "max_rx_gap_ms", "parser_errors", "unknown_lines",
            "fw_serial_tx_us", "fw_max_serial_tx_us", "fw_telem_attempted", "fw_telem_completed",
            "fw_set_control_count", "fw_set_enable_count", "fw_command_age_ms",
        ))
        self._panel(top, "PC runtime / GUI / recorder", 1, 0, (
            "pc_runtime_process_us", "runtime_process_us_max", "pc_gui_lag_ms", "gui_lag_ms_max",
            "pc_event_queue_depth", "event_queue_depth_max", "pc_recorder_queue_depth", "recorder_queue_depth_max",
            "recorder_enqueue_us_max", "recorder_write_us_max", "pc_packet_rate_hz", "pc_telemetry_state",
        ))

        conflict = ttk.LabelFrame(top, text="Evidence-based conflict detector", padding=8)
        conflict.grid(row=1, column=1, sticky="nsew", padx=4, pady=4)
        self.findings_text = tk.Text(conflict, height=12, wrap="word")
        self.findings_text.pack(fill="both", expand=True)
        self.findings_text.configure(state="disabled")

        timeline = ttk.LabelFrame(top, text="Live event timeline", padding=8)
        timeline.grid(row=2, column=0, columnspan=2, sticky="nsew", padx=4, pady=4)
        self.timeline_text = tk.Text(timeline, height=12, wrap="none")
        self.timeline_text.pack(fill="both", expand=True)

        controls = ttk.Frame(top)
        controls.grid(row=3, column=0, columnspan=2, sticky="ew", padx=4, pady=4)
        for phase in ("CONNECTED_IDLE", "SYSTEM_RUNNING", "RECORDING", "LIVE_PLOTS", "SETTINGS_PUSH", "MOTOR_ENABLE_BENCH", "CUSTOM_EVENT"):
            ttk.Button(controls, text=phase, command=lambda value=phase: self.collector.mark_phase(value)).pack(side="left", padx=2)
        ttk.Button(controls, text="Finalize ZIP (end capture)", command=self._finalize_now).pack(side="right", padx=2)
        self.output_label = ttk.Label(controls, text=str(self.collector.zip_path))
        self.output_label.pack(side="right", padx=8)

        self.root.after(250, self._tick)

    def _panel(self, parent: Any, title: str, row: int, column: int, keys: Iterable[str]) -> None:
        from tkinter import ttk

        frame = ttk.LabelFrame(parent, text=title, padding=8)
        frame.grid(row=row, column=column, sticky="nsew", padx=4, pady=4)
        frame.columnconfigure(1, weight=1)
        for idx, key in enumerate(keys):
            ttk.Label(frame, text=key).grid(row=idx, column=0, sticky="w", padx=(0, 8))
            value = ttk.Label(frame, text="—")
            value.grid(row=idx, column=1, sticky="w")
            self.labels[key] = value

    def _finalize_now(self) -> None:
        path = self.collector.finalize()
        self.output_label.configure(text=f"Saved: {path}")

    def _tick(self) -> None:
        now = time.monotonic()
        expected = self._last_tick + 0.25
        gui_lag_ms = max(0.0, (now - expected) * 1000.0)
        self._last_tick = now

        runtime = getattr(self.app, "runtime", None)
        snapshot = None
        event_queue_depth = 0
        recorder_queue_depth = 0
        packet_rate = 0.0
        telemetry_state = "DISCONNECTED"
        recording_active = False
        if runtime is not None:
            try:
                snapshot = runtime.snapshot()
                packet_rate = float(snapshot.packet_rate_hz)
                telemetry_state = str(snapshot.telemetry_state)
                recording_active = bool(snapshot.recording_active)
                event_queue_depth = int(self.app.event_queue.qsize())
                recorder = getattr(runtime, "recorder", None)
                inner_recorder = getattr(recorder, "_inner", recorder)
                write_queue = getattr(inner_recorder, "_write_queue", None)
                recorder_queue_depth = write_queue.qsize() if write_queue is not None else 0
            except Exception as exc:
                self.collector.record_event("observer_error", f"snapshot_failed: {exc}")

        if now - self._last_metric_emit >= 0.5:
            self._last_metric_emit = now
            self.collector.record_pc_metric(
                {
                    "gui_lag_ms": round(gui_lag_ms, 3),
                    "event_queue_depth": event_queue_depth,
                    "recorder_queue_depth": recorder_queue_depth,
                    "packet_rate_hz": round(packet_rate, 2),
                    "telemetry_state": telemetry_state,
                    "recording_active": recording_active,
                }
            )

        live = self.collector.live_snapshot()
        for key, label in self.labels.items():
            value = live.get(key, "—")
            label.configure(text=str(value))

        findings = self.collector.live_findings()
        self.findings_text.configure(state="normal")
        self.findings_text.delete("1.0", "end")
        for item in findings:
            self.findings_text.insert("end", f"[{item['severity']}] {item['title']}\n{item['evidence']}\n→ {item['action']}\n\n")
        self.findings_text.configure(state="disabled")

        events = list(self.collector.events)[-18:]
        self.timeline_text.delete("1.0", "end")
        for item in events:
            self.timeline_text.insert("end", f"{item.get('elapsed_s', 0):8.3f}s  {item.get('kind','')}  {item.get('message','')}\n")

        if self.root.winfo_exists():
            self.root.after(250, self._tick)
