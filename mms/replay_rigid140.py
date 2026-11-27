"""Profile the upstream CPU solver during ordinary MMS playback of the rigid140 fixture."""

import argparse
import csv
import ctypes
import json
from pathlib import Path
import re
import shutil
import statistics
import sys
import time
import uuid


def stage_scene(userfile, case):
    # PMM v2 stores its first model's path in a 256-byte field following
    # the two counted model names. Rebase only the staged fixture.
    data = bytearray((userfile / "测试刚体.pmm").read_bytes())
    if not data.startswith(b"Polygon Movie maker 0002") or data[54] != 1:
        raise ValueError("expected the single-model rigid140 PMM v2 fixture")
    offset = 56
    for _ in range(2):
        offset += 1 + data[offset]
    model = userfile / "Model" / "Miku_Hatsune_Ver2.pmd"
    stored_path = data[offset:offset + 256].split(b"\0", 1)[0]
    if not model.is_file() or not stored_path.endswith(model.name.encode()):
        raise ValueError(f"fixture does not reference {model.name} or model is missing")
    # Keep the path ASCII in the file and stage the PMD's companion textures.
    assets = case / "UserFile" / "Model"
    assets.mkdir(parents=True)
    for path in model.parent.iterdir():
        if path == model or (path.is_file() and path.suffix.lower() in
                             {".bmp", ".sph", ".spa", ".png", ".tga", ".jpg"}):
            shutil.copy2(path, assets)
    path = b"UserFile\\Model\\" + model.name.encode()
    data[offset:offset + 256] = path.ljust(256, b"\0")
    scene = case / "rigid140.pmm"
    scene.write_bytes(data)
    return scene


def profile(text):
    samples = []
    for advance in text.split("====== advance ======")[1:]:
        end = re.search(r"===== advance: (\d+) msec =====", advance)
        if end:
            block = advance[:end.start()]
            row = {
                "advance_ms": int(end[1]),
                "pcg_iterations": sum(map(int, re.findall(r"\* iter: (\d+)", block))),
                "linear_solves": block.count("> linsolve..."),
            }
            # asm_contact runs inside matrix_assembly; these two timings overlap.
            for stage in ("matrix_assembly", "asm_contact", "check_intersection", "linsolve"):
                row[stage + "_ms"] = sum(map(int, re.findall(rf"> {stage}\.\.\.(\d+) msec", block)))
            samples.append(row)
    return samples


def measure_playback(editor, child, log, playback, report, steps):
    def loaded_window():
        for hwnd, kind, title in editor.windows():
            if kind == "#32770":
                raise RuntimeError(f"host dialog: {title}")
            if kind == "Polygon Movie Maker" and "rigid140" in title.lower():
                return hwnd

    main_window = editor.wait(loaded_window, "scene load", timeout=60)
    play = editor.api.GetDlgItem(main_window, 408)
    if not play:
        raise RuntimeError("missing host playback control")
    stop_edit = editor.api.GetDlgItem(main_window, 410)
    end = ctypes.create_unicode_buffer("300000")
    if not stop_edit or not editor.send(stop_edit, 0x000c, 0, ctypes.addressof(end)):
        raise RuntimeError("could not set the host playback end frame")
    with log.open("rb") as output:
        output.seek(0, 2)
        editor.send(main_window, 0x111, 408, play)
        data = bytearray()
        deadline = time.monotonic() + 120
        while child.poll() is None and time.monotonic() < deadline:
            data.extend(output.read())
            report["samples"] = profile(data.decode("utf-8", errors="replace"))[:steps]
            if len(report["samples"]) == steps:
                break
            time.sleep(.1)
    samples = report["samples"]
    if len(samples) != steps:
        raise RuntimeError(f"only {len(samples)} playback advances, exit={child.poll()}")
    report["means"] = {key: round(statistics.mean(row[key] for row in samples), 2) for key in samples[0]}
    editor.send(main_window, 0x111, 408, play)

    # The host buffers measurements while playing and flushes on an idle tick.
    # Closing the window immediately after Stop can preempt that tick.
    deadline = time.monotonic() + 15
    while child.poll() is None and time.monotonic() < deadline:
        if playback.is_file() and playback.stat().st_size:
            report["audit_flushed_before_close"] = True
            break
        time.sleep(.05)
    if child.poll() is None:
        editor.post(main_window, 0x10)
        child.wait(timeout=60)
    if child.returncode != 0:
        raise RuntimeError(f"host exited with 0x{child.returncode:08x} after playback")
    if not report["audit_flushed_before_close"]:
        raise RuntimeError("the host did not flush its frame audit after Stop")


def verify_playback(log, trace, playback, report):
    solver = log.read_text(encoding="utf-8", errors="replace")
    host = trace.read_text(encoding="utf-8", errors="replace")
    if "MMS_PPF_BRIDGE active: bodies=46 joints=27" not in solver:
        raise RuntimeError("rigid140 bridge world was not selected")
    if "MMS_PPF_BRIDGE fallback" in solver or "rejected its step result" in host:
        raise RuntimeError("host or solver rejected the workload")
    with playback.open(newline="", encoding="ascii") as stream:
        frames = list(csv.DictReader(stream))
    report["presented_frames"] = len(frames)
    if (len(frames) < 2 or float(frames[-1]["seconds"]) <= float(frames[0]["seconds"])
            or any(frame["bones"] != "140" or frame["finite"] != "1" for frame in frames)):
        raise RuntimeError("missing forward playback with 140 finite bone poses")


def main():
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mms", type=Path, default=project.parent / "MMS-ABI-integration",
                        help="MMS source checkout with the private desktop test helpers")
    parser.add_argument("--host-dir", type=Path, help="directory containing the production MMS executable")
    parser.add_argument("--plugin-dir", type=Path, default=project / "build/Release/PPFBone")
    parser.add_argument("--userfile", type=Path, default=project.parent / "tests/UserFile",
                        help="fixture directory containing 测试刚体.pmm and Model/")
    parser.add_argument("--out", type=Path, required=True, help="parent directory for a new private run and its logs")
    parser.add_argument("--steps", type=int, default=20,
                        help="number of completed advances to sample after pressing Play")
    args = parser.parse_args()
    if args.steps < 3:
        parser.error("at least three advances are needed to check that playback progressed")
    tests = args.mms.resolve() / "tests"
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(tests), str(tests / "plugins")]
    from private_ui_desktop import gui_test_host, private_desktop
    from run_camera_motion_write_probe import Editor, isolated_env

    host_dir = args.host_dir or args.mms / "build/modern/Release"
    case = args.out.resolve() / ("rigid140-" + uuid.uuid4().hex[:12])
    case.mkdir(parents=True)
    print(case, flush=True)
    scene = stage_scene(args.userfile.resolve(), case)
    exe = Path(shutil.copy2(host_dir / "MikuMikuStudio.exe", case))
    for name in ("MMDFacade.dll", "MMHack.dll"):
        shutil.copy2(host_dir / name, case)
    package = case / "PLUGINS" / "PPFBone"
    package.mkdir(parents=True)
    for name in ("MmsPPFBone.dll", "ppf_mms_bridge.dll"):
        shutil.copy2(args.plugin_dir / name, package)
    log = case / "solver.log"
    trace = case / "host.log"
    playback = case / "playback.csv"
    env = isolated_env(case)
    # Playback uses no IME. On a private desktop its text services can block
    # the MMS UI thread in DestroyWindow during shutdown.
    env.update(MMS_PPF_BRIDGE="1", MMS_TEST_DISABLE_IME="1", MIKUMIKUSTUDIO_TRACE_FILE=str(trace),
               MIKUMIKUSTUDIO_PLAYBACK_AUDIT=str(playback))
    report = {"samples": [], "host_exit": None, "audit_flushed_before_close": False,
              "host": str(host_dir.resolve()), "plugin": str(args.plugin_dir.resolve()),
              "scene": str(args.userfile.resolve() / "测试刚体.pmm")}
    try:
        with private_desktop() as desktop:
            cmd = [str(exe), "--dx9", "--test-ui=isolated", "--test-desktop=" + desktop, str(scene)]
            with gui_test_host(cmd, case, desktop, env, log) as child:
                try:
                    measure_playback(Editor(child), child, log, playback, report, args.steps)
                finally:
                    # The context manager terminates a child that is still running on failure.
                    # Record its own exit or a pending cleanup before that happens.
                    report["host_exit"] = child.poll()
                    report["runner_cleanup_required"] = report["host_exit"] is None
        verify_playback(log, trace, playback, report)
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        (case / "profile.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"{len(report['samples'])} completed solver advances: {report['means']}")


if __name__ == "__main__":
    main()
