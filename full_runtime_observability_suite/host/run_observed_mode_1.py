from __future__ import annotations

import argparse
import sys
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Launch the real Mode 1 GUI with integrated full-runtime observability.")
    parser.add_argument("--master", required=True, help="Path to the current Thesis_master folder")
    parser.add_argument("--port", default="COM3", help="Serial port (default: COM3)")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    master = Path(args.master).resolve()
    if not (master / "computer" / "runtime" / "system_runtime.py").exists():
        raise SystemExit(f"Invalid Thesis_master path: {master}")

    sys.path.insert(0, str(master))
    sys.path.insert(0, str(Path(__file__).resolve().parent))

    from observer_runtime import EvidenceCollector, ObservabilityWindow, ObservedSystemRuntime, ObservedTrialRecorder
    from computer.modes.mode_paths import MODE_1_ID, mode_data_paths
    from computer.runtime.gui_state import RuntimeConfig
    from computer.runtime.settings import load_host_settings_yaml
    from computer.system_control_gui.system_control_gui import SystemControlGuiApp

    import tkinter as tk

    collector = EvidenceCollector(master)
    paths = mode_data_paths(MODE_1_ID, project_root=master, create=True)
    config_path = master / "settings" / "current.yaml"
    settings = load_host_settings_yaml(config_path)
    settings.gui.default_source = "serial"
    settings.gui.default_serial_port = args.port
    settings.logging.base_dir = str(paths.recorder_root)
    config = RuntimeConfig(
        source="serial",
        serial_port=args.port,
        baud=settings.stream.serial_baud,
        update_period_ms=settings.gui.update_period_ms,
        plot_buffer_seconds=settings.gui.plot_buffer_seconds,
        logging_base_dir=paths.recorder_root,
        config_path=config_path,
        settings=settings,
    )

    root = tk.Tk()

    def runtime_factory(runtime_config, event_queue):
        recorder = ObservedTrialRecorder(base_dir=paths.recorder_root, collector=collector)
        return ObservedSystemRuntime(
            runtime_config,
            event_queue=event_queue,
            collector=collector,
            recorder=recorder,
        )

    app = SystemControlGuiApp(root, initial_config=config, runtime_factory=runtime_factory)
    ObservabilityWindow(root, app, collector)

    original_close = app._on_close

    def close_with_report() -> None:
        try:
            original_close()
        finally:
            path = collector.finalize()
            print(f"\nDiagnostic ZIP: {path}")

    root.protocol("WM_DELETE_WINDOW", close_with_report)
    collector.record_event("suite", "observed_mode_1_started", master=str(master), port=args.port)
    try:
        root.mainloop()
    finally:
        path = collector.finalize()
        print(f"\nDiagnostic ZIP: {path}")


if __name__ == "__main__":
    main()
