#!/usr/bin/env python3
"""
Parallel Bayesian tuning of the X-position -> velocity -> pitch -> pitch-rate
cascade, minimising the time for X to reach (and stay at) its set point.

Each trial:
  1. samples gains, writes them to <trial_dir>/overrides.json
  2. starts the sim (--sim-cmd) in its own process group with isolated
     ROS_DOMAIN_ID / GZ_PARTITION, waits --sim-warmup seconds
  3. runs the controller script (--ctrl-cmd) until the trajectory finishes
  4. kills everything, reads <trial_dir>/result.json, computes a cost

Placeholders usable in --sim-cmd / --ctrl-cmd:
  {slot}  worker slot 1..N (also ROS_DOMAIN_ID)    {port}  base_port + slot - 1
  {dir}   trial directory                          {out}   result.json path
  {overrides}  overrides.json path

Env vars given to both processes:
  ROS_DOMAIN_ID, GZ_PARTITION, ROS_LOCALHOST_ONLY, PID_OVERRIDES, TUNE_OUTPUT

Example:
  python tune_x_pitch.py --workers 4 --trials 120 \
    --sim-cmd "ros2 launch sala4_bringup crazyflie_simulation.launch.py" \
    --ctrl-cmd "python /abs/path/host_pwm_position.py --uri udp://127.0.0.1:{port} --no-land"
"""

import argparse
import csv
import json
import os
import queue
import shlex
import signal
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import optuna

# name: (default, low, high). low > 0 -> log-uniform, low == 0 -> linear.
SPACE = {
    # position X -> velocity setpoint
    "PID_POS_X_KP": (9.0, 2.0, 20.0),
    "PID_POS_X_KI": (1.0, 0.0, 3.0),
    "PID_POS_X_KD": (0.0, 0.0, 1.0),
    "PID_POS_VEL_X_MAX": (1.0, 0.5, 3.0),  # caps speed: 1 m/s => >=1 s for a 1 m step
    # velocity X -> pitch setpoint
    "PID_VEL_X_KP": (50.0, 10.0, 150.0),
    "PID_VEL_X_KI": (0.2, 0.0, 5.0),
    "PID_VEL_X_KD": (0.0, 0.0, 5.0),
    # pitch attitude
    "PID_PITCH_KP": (4.0, 1.0, 15.0),
    "PID_PITCH_KI": (0.0, 0.0, 5.0),
    "PID_PITCH_KD": (0.01, 0.0, 1.0),
    # pitch rate (inner loop)
    "PID_PITCH_RATE_KP": (200.0, 60.0, 500.0),
    "PID_PITCH_RATE_KI": (400.0, 0.0, 800.0),
    "PID_PITCH_RATE_KD": (2.5, 0.0, 8.0),
}

FAIL_COST = 20.0  # worse than any non-crashed run (window 4 s + capped overshoot)


# --------------------------------------------------------------------------- #
# Scoring
# --------------------------------------------------------------------------- #
def _fail(reason):
    return {"cost": FAIL_COST, "status": reason, "t_rise": None,
            "t_settle": None, "overshoot": None, "zdev": None}


def score_run(path, window=4.0, w_overshoot=5.0, band_frac=0.05, min_band=0.02):
    """Cost = mean over X setpoint steps of (settling time + w * overshoot)."""
    try:
        d = json.loads(Path(path).read_text())
        t = np.asarray(d["time_s"], float)
        x = np.asarray(d["x_meas"], float)
        sp = np.asarray(d["x_sp"], float)
        z = np.asarray(d["z_meas"], float)
        zsp = np.asarray(d["z_sp"], float)
    except FileNotFoundError:
        return _fail("no_result_file")
    except Exception as exc:  # bad json / missing key
        return _fail(f"bad_result:{exc}")

    n = min(len(t), len(x), len(sp), len(z), len(zsp))
    if n < 50:
        return _fail("too_short")
    t, x, sp, z, zsp = t[:n], x[:n], sp[:n], z[:n], zsp[:n]
    if not (np.all(np.isfinite(x)) and np.all(np.isfinite(z))):
        return _fail("nan")

    dsp = np.abs(np.diff(sp))
    if dsp.max() < 0.2:
        return _fail("no_x_step_in_setpoint")
    idx = np.flatnonzero(dsp > 0.5 * dsp.max()) + 1
    idx = idx[np.insert(np.diff(idx) > 5, 0, True)]  # de-duplicate adjacent hits

    # Altitude sanity from the first X step on (takeoff happens before it).
    zdev = float(np.max(np.abs(z[idx[0]:] - zsp[idx[0]:])))
    if zdev > 0.5:
        return _fail("altitude_loss")

    costs, rises, settles, overs = [], [], [], []
    for k, i in enumerate(idx):
        end = idx[k + 1] if k + 1 < len(idx) else n
        end = max(min(end, int(np.searchsorted(t, t[i] + window))), i + 2)
        tt = t[i:end] - t[i]
        xx = x[i:end]
        x0, tgt = sp[i - 1], float(np.median(sp[i:end]))
        step = tgt - x0
        W = float(tt[-1])

        hit = np.flatnonzero((xx - x0) / step >= 0.9)
        t_rise = float(tt[hit[0]]) if hit.size else W

        band = max(band_frac * abs(step), min_band)
        out = np.flatnonzero(np.abs(xx - tgt) > band)
        if not out.size:
            t_settle = 0.0
        elif out[-1] == len(tt) - 1:
            t_settle = W  # never settled
        else:
            t_settle = float(tt[out[-1] + 1])

        over = float(max(0.0, np.max((xx - tgt) * np.sign(step)) / abs(step)))
        over = min(over, 2.0)

        costs.append(t_settle + w_overshoot * over)
        rises.append(t_rise)
        settles.append(t_settle)
        overs.append(over)

    cost = float(np.mean(costs)) + 2.0 * max(0.0, zdev - 0.1)
    return {"cost": cost, "status": "ok", "t_rise": float(np.mean(rises)),
            "t_settle": float(np.mean(settles)), "overshoot": float(np.mean(overs)),
            "zdev": zdev}


# --------------------------------------------------------------------------- #
# Running one isolated simulation
# --------------------------------------------------------------------------- #
def _spawn(cmd, env, cwd, log_path):
    log = open(log_path, "w")
    proc = subprocess.Popen(shlex.split(cmd), env=env, cwd=cwd, stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)
    return proc, log


def _kill(proc, log):
    if proc is not None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            pass
        try:  # sweep up anything (gz sim, bridge) still in the group
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    if log is not None:
        log.close()


def run_trial(slot, trial_dir, overrides, args):
    trial_dir.mkdir(parents=True, exist_ok=True)
    ov_path = trial_dir / "overrides.json"
    out_path = trial_dir / "result.json"
    ov_path.write_text(json.dumps(overrides, indent=2))

    env = os.environ.copy()
    env.update(
        ROS_DOMAIN_ID=str(slot),
        GZ_PARTITION=f"tune_{slot}",
        ROS_LOCALHOST_ONLY="1",
        PID_OVERRIDES=str(ov_path),
        TUNE_OUTPUT=str(out_path),
    )
    fmt = dict(slot=slot, port=args.base_port + slot - 1, dir=trial_dir,
               out=out_path, overrides=ov_path)

    sim = sim_log = ctrl = ctrl_log = None
    status = "ok"
    try:
        sim, sim_log = _spawn(args.sim_cmd.format(**fmt), env, trial_dir,
                              trial_dir / "sim.log")
        time.sleep(args.sim_warmup)
        if sim.poll() is not None:
            return _fail("sim_died_on_startup")
        ctrl, ctrl_log = _spawn(args.ctrl_cmd.format(**fmt), env, trial_dir,
                                trial_dir / "ctrl.log")
        try:
            ctrl.wait(timeout=args.timeout)
        except subprocess.TimeoutExpired:
            status = "timeout"
    finally:
        _kill(ctrl, ctrl_log)
        _kill(sim, sim_log)
        time.sleep(0.5)

    res = score_run(out_path, args.window, args.w_overshoot)
    if status == "timeout" and res["status"] == "ok":
        res["status"] = "ok_after_timeout"
    return res


# --------------------------------------------------------------------------- #
# Optimisation driver
# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim-cmd", help="long-running sim launch command")
    ap.add_argument("--ctrl-cmd", help="controller command; exits when trajectory ends")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--trials", type=int, default=100)
    ap.add_argument("--sim-warmup", type=float, default=8.0)
    ap.add_argument("--timeout", type=float, default=40.0, help="per-trial controller timeout (s)")
    ap.add_argument("--base-port", type=int, default=19850)
    ap.add_argument("--out-dir", default="tuning_runs")
    ap.add_argument("--window", type=float, default=4.0, help="seconds scored after each step")
    ap.add_argument("--w-overshoot", type=float, default=5.0,
                    help="seconds of penalty per 100%% overshoot")
    ap.add_argument("--exclude", nargs="*", default=[],
                    help="constants to freeze, e.g. PID_POS_VEL_X_MAX")
    ap.add_argument("--revalidate", type=int, default=3, help="re-run the top K at the end")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--score-only", metavar="RESULT_JSON",
                    help="just score an existing result.json and exit")
    args = ap.parse_args()

    if args.score_only:
        print(json.dumps(score_run(args.score_only, args.window, args.w_overshoot), indent=2))
        return
    if not (args.sim_cmd and args.ctrl_cmd):
        ap.error("--sim-cmd and --ctrl-cmd are required")

    space = {k: v for k, v in SPACE.items() if k not in args.exclude}
    defaults = {k: v[0] for k, v in space.items()}
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    slots = queue.Queue()
    for s in range(1, args.workers + 1):
        slots.put(s)  # threads share this queue, so slots are never double-booked

    csv_lock = threading.Lock()
    csv_path = out_dir / "trials.csv"

    def log_row(tag, params, res):
        row = {"trial": tag, "cost": res["cost"], "status": res["status"],
               "t_rise": res["t_rise"], "t_settle": res["t_settle"],
               "overshoot": res["overshoot"], "zdev": res["zdev"], **params}
        with csv_lock:
            new = not csv_path.exists()
            with open(csv_path, "a", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(row))
                if new:
                    w.writeheader()
                w.writerow(row)

    def evaluate(tag, params):
        slot = slots.get()
        try:
            res = run_trial(slot, out_dir / f"trial_{tag}", params, args)
        finally:
            slots.put(slot)
        log_row(tag, params, res)
        print(f"[{tag}] cost={res['cost']:.3f} status={res['status']} "
              f"settle={res['t_settle']} overshoot={res['overshoot']}", flush=True)
        return res

    def objective(trial):
        params = {}
        for name, (_, lo, hi) in space.items():
            params[name] = trial.suggest_float(name, lo, hi, log=lo > 0)
        res = evaluate(f"{trial.number:04d}", params)
        for k in ("t_rise", "t_settle", "overshoot", "zdev"):
            trial.set_user_attr(k, res[k])
        return res["cost"]

    optuna.logging.set_verbosity(optuna.logging.WARNING)
    sampler = optuna.samplers.TPESampler(
        seed=args.seed, multivariate=True, constant_liar=True, n_startup_trials=20)
    study = optuna.create_study(direction="minimize", sampler=sampler)
    study.enqueue_trial(defaults)  # trial 0 = your current gains (baseline)
    study.optimize(objective, n_trials=args.trials, n_jobs=args.workers)

    best = study.best_trial
    print(f"\nBest cost {best.value:.3f} (baseline trial 0: {study.trials[0].value:.3f})")

    # Re-run the top K: wall-clock timing makes runs slightly noisy.
    done = sorted((t for t in study.trials if t.value is not None and t.value < FAIL_COST),
                  key=lambda t: t.value)[: args.revalidate]
    if done:
        print(f"Re-validating top {len(done)}...")
        with ThreadPoolExecutor(max_workers=args.workers) as ex:
            reruns = list(ex.map(lambda t: evaluate(f"{t.number:04d}_rerun", dict(t.params)), done))
        scored = [(t.value, r["cost"], t.params) for t, r in zip(done, reruns)]
        scored.sort(key=lambda s: (s[0] + s[1]) / 2)
        best_params = scored[0][2]
        print(f"Most repeatable: original {scored[0][0]:.3f}, rerun {scored[0][1]:.3f}")
    else:
        best_params = dict(best.params)

    full = {**defaults, **best_params}
    (out_dir / "best_overrides.json").write_text(json.dumps(full, indent=2))
    print("\nPaste into pid_constants.py:")
    for k, v in full.items():
        print(f"{k} = {v:.4g}")


if __name__ == "__main__":
    main()