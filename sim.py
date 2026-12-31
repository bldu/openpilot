#!/usr/bin/env python3
"""Run openpilot with MetaDrive (headless by default)."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from contextlib import suppress

ROOT = Path(__file__).resolve().parent
VENV = ROOT / ".venv" / "bin"


def run_bridge():
  from multiprocessing import Queue
  from openpilot.tools.sim.bridge.common import control_cmd_gen
  from openpilot.tools.sim.bridge.metadrive.metadrive_bridge import MetaDriveBridge

  queue = Queue()
  bridge = MetaDriveBridge(dual_camera=False, high_quality=False)
  bridge.should_render = False

  worker = bridge.run(queue)
  if sys.stdin.isatty():
    import threading
    from openpilot.tools.sim.lib.keyboard_ctrl import keyboard_poll_thread
    threading.Thread(target=keyboard_poll_thread, args=(queue,), daemon=True).start()
  signal.signal(signal.SIGTERM, lambda *_: queue.put(control_cmd_gen("quit")))
  deadline = time.monotonic() + 90
  while worker.is_alive() and not bridge.started.value:
    if time.monotonic() >= deadline:
      print("MetaDrive startup timed out", file=sys.stderr)
      os._exit(1)
    worker.join(0.25)
  if bridge.started.value:
    print("Simulation bridge ready", flush=True)
  worker.join()
  return worker.exitcode


def stop(processes):
  if len(processes) == 2:
    processes[1].terminate()
    with suppress(subprocess.TimeoutExpired):
      processes[1].wait(timeout=3)
  for proc in reversed(processes):
    with suppress(ProcessLookupError):
      os.killpg(proc.pid, signal.SIGTERM)
  deadline = time.monotonic() + 5
  for proc in processes:
    with suppress(subprocess.TimeoutExpired):
      proc.wait(timeout=max(0, deadline - time.monotonic()))
  for proc in processes:
    with suppress(ProcessLookupError):
      os.killpg(proc.pid, signal.SIGKILL)
    proc.wait()


def interrupt(signum, frame):
  raise KeyboardInterrupt


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  modes = parser.add_mutually_exclusive_group()
  modes.add_argument("--ui", action="store_true", help="Show only the openpilot UI (MetaDrive stays offscreen)")
  scenarios = parser.add_mutually_exclusive_group()
  scenarios.add_argument("--scenario", choices=("follow", "emergency-brake", "stop-go", "cut-in", "cut-out", "s-curve"),
                        help="Driving scenario (default: follow)")
  scenarios.add_argument("--lead-start", action=argparse.BooleanOptionalAction,
                         help="Start behind a stopped lead vehicle that pulls away after engagement (default: enabled)")
  modes.add_argument("--longitudinal", action="store_true", help="Run only the longitudinal control tests")
  parser.add_argument("--duration", type=int, help="Stop after this many seconds, including startup (default: run until interrupted)")
  args = parser.parse_args()
  if (args.lead_start is not None or args.scenario) and args.longitudinal:
    parser.error("Driving scenarios require the full simulator")
  if args.lead_start is None:
    args.lead_start = not args.longitudinal
  if args.duration is not None and (args.duration <= 0 or args.longitudinal):
    parser.error("--duration requires a positive integer and cannot be used with --longitudinal")

  os.chdir(ROOT)
  if (VENV / "python").exists() and Path(sys.prefix) != VENV.parent:
    os.execv(VENV / "python", [str(VENV / "python"), __file__, *sys.argv[1:]])
  os.environ["PATH"] = str(Path(sys.executable).parent) + os.pathsep + os.environ["PATH"]
  os.environ["PYTHONPATH"] = str(ROOT) + os.pathsep + os.environ.get("PYTHONPATH", "")
  if args.longitudinal:
    os.execl(sys.executable, sys.executable, "-m", "unittest", "openpilot.selfdrive.test.longitudinal_maneuvers.test_longitudinal")

  from openpilot.common.prefix import OpenpilotPrefix
  blocked = [name for name in os.environ.get("BLOCK", "").split(",") if name and name != "ui"]
  if args.ui:
    # The simulator launcher disables the UI when CI is set.
    os.environ.pop("CI", None)
    os.environ.setdefault("BIG", "1")
    if sys.platform == "darwin":
      # Avoid reopening an RGFW OpenGL context after the auto-scale probe window.
      os.environ.setdefault("SCALE", "0.6" if os.environ["BIG"] == "1" else "1.0")
  else:
    blocked.append("ui")
  os.environ["BLOCK"] = ",".join(blocked)
  signal.signal(signal.SIGTERM, interrupt)
  processes = []
  with OpenpilotPrefix():
    try:
      mode = "with UI" if args.ui else "headless"
      scenario = (args.scenario or "follow") if args.lead_start else "empty"
      print(f"Starting simulation {mode}: {scenario}. Press Ctrl+C to stop.", flush=True)
      start = time.monotonic()
      processes.append(subprocess.Popen(["bash", "-e", "openpilot/tools/sim/launch_openpilot.sh"], start_new_session=True))
      command = [sys.executable, __file__, "--bridge-worker"]
      if args.lead_start:
        from openpilot.cereal import messaging
        sm = messaging.SubMaster(["carState", "selfdriveState", "radarState", "modelV2", "longitudinalPlan", "carControl"])
      processes.append(subprocess.Popen(command, start_new_session=True, env={**os.environ, "METADRIVE_SCENARIO": scenario}))
      while True:
        for name, proc in zip(("manager", "MetaDrive"), processes):
          if proc.poll() is not None:
            if name == "MetaDrive" and proc.returncode == 0:
              return 0
            print(f"{name} exited early with status {proc.returncode}", file=sys.stderr)
            return 1
        if args.duration and time.monotonic() - start >= args.duration:
          return 0
        if args.lead_start:
          sm.update(0)
          if sm.updated["modelV2"] and len(sm["modelV2"].leadsV3):
            car = sm["carState"]
            lead = sm["radarState"].leadOne
            prob = sm["modelV2"].leadsV3[0].prob
            print(f"Ego: t={time.monotonic()-start:.2f}s active={sm['selfdriveState'].active} speed={car.vEgo:.2f}m/s "
                  f"gas={car.gasPressed} leadProb={prob:.2f} tracked={lead.present} gap={lead.dRel:.1f}m "
                  f"stop={sm['longitudinalPlan'].shouldStop} accel={sm['carControl'].actuators.accel:.2f}", flush=True)
        time.sleep(0.25)
    except KeyboardInterrupt:
      return 130
    finally:
      stop(processes)


if __name__ == "__main__":
  sys.exit(run_bridge() if sys.argv[1:2] == ["--bridge-worker"] else main())
