#!/usr/bin/env python3
"""
Try hover commands and PWM<->thrust conversions through the ros:// cflib driver.

No controller: you choose the thrust command (or raw PWM), this script turns it
into 4 motor PWM values exactly like host_pwm_position.py (mixer -> battery
compensation -> cap), sends them through cflib, and reports what the simulated
drone did (height, climb rate, attitude, gyro).

Examples
  # 1. see the conversions, no sim needed
  python3 driver_hover_test.py --table

  # 2. hold a few thrust commands (cmd units, hover = 36000), 2 s each
  python3 driver_hover_test.py --model cubic --steps 30000,34000,36000,38000,42000

  # 3. same commands, but the driver uses a DIFFERENT conversion (a mismatch)
  python3 driver_hover_test.py --model cubic --driver-model quadratic --steps 36000

  # 4. slow ramp 30000 -> 40000 over 6 s
  python3 driver_hover_test.py --ramp 30000,40000 --duration 6

  # 5. raw PWM straight to all four motors (skips the script-side conversion)
  python3 driver_hover_test.py --pwm-steps 20000,30000,34000,48000

  # 6. do the roll/pitch/yaw demands move the drone the right way? (+D, -D, +D doublet per axis)
  python3 driver_hover_test.py --axis-test

  # try the script itself with no ROS/Gazebo (crude built-in physics)
  python3 driver_hover_test.py --fake --axis-test

Safety: motors are zeroed at the end, on Ctrl-C, on tilt > --max-tilt, on
height > --max-z, and if the state stream stops.
"""

import argparse
import csv
import math
import os
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import pwm_models as pm  # noqa: E402

IDLE_THRUST = 7000
UINT16_MAX = 65535
GRAVITY = 9.80665
MOTOR_RAW_PORT = 0x09


# ====================================================================== mixing
def mix_to_pwm(thrust, roll, pitch, yaw, script_model):
    """Same chain as host_pwm_position.py: mixer -> compensation -> cap."""
    r, p = roll / 2.0, pitch / 2.0
    cmds = [
        thrust - r + p + yaw,
        thrust - r - p - yaw,
        thrust + r - p + yaw,
        thrust + r + p - yaw,
    ]
    comp = [pm.thrust_cmd_to_pwm(c, script_model) for c in cmds]
    reduction = max(0.0, max(comp) - UINT16_MAX)
    return [int(max(IDLE_THRUST, c - reduction)) for c in comp]


# ====================================================================== table
def print_table(args):
    omega_hover = args.omega_hover or math.sqrt(args.mass * GRAVITY / (4 * args.kf))
    cmds = [int(c) for c in args.table_cmds.split(",")]
    print(f"\nHover rotor speed omega_hover = {omega_hover:.0f} rad/s "
          f"(mass {args.mass} kg, kf {args.kf:g}); hover thrust command = {args.hover_cmd:.0f}\n")
    print("A) SCRIPT side: thrust command -> PWM")
    print(f"{'cmd':>8} " + " ".join(f"{m:>10}" for m in pm.SCRIPT_MODELS))
    for c in cmds:
        print(f"{c:8d} " + " ".join(f"{pm.thrust_cmd_to_pwm(c, m):10.0f}" for m in pm.SCRIPT_MODELS))
    sm = args.script_model or args.model
    print(f"\nB) DRIVER side, for PWM produced by the '{sm}' script model:")
    print("   thrust / weight of the simulated drone (all 4 rotors equal). Matched model -> cmd/hover.\n")
    print(f"{'cmd':>8} {'PWM':>8} {'cmd/hover':>10} " + " ".join(f"{m:>10}" for m in pm.DRIVER_MODELS))
    mg = args.mass * GRAVITY
    for c in cmds:
        pwm = pm.thrust_cmd_to_pwm(c, sm)
        tw = []
        for d in pm.DRIVER_MODELS:
            w = pm.pwm_to_omega(pwm, d, omega_hover, args.hover_cmd, args.omega_max)
            tw.append(4 * args.kf * w * w / mg)
        print(f"{c:8d} {pwm:8.0f} {c / args.hover_cmd:10.2f} " + " ".join(f"{x:10.2f}" for x in tw))
    print("\nColumns are the driver's pwm_model. Only the column equal to the script "
          "model gives T/W = cmd/hover.\n'direct' is the old MotorRaw scaling "
          "(omega = PWM/65535*omega_max).\n")


# ====================================================================== toy sim
class ToySim:
    """Crude rigid body, ONLY so this script can be tried without Gazebo.
    Passing the axis test here shows the script works, not that Gazebo does."""

    def __init__(self, cfg, args):
        self.args = args
        self.omega_hover = float(cfg["omega_hover"])
        self.model = cfg["pwm_model"]
        self.hover_cmd = float(cfg["hover_cmd"])
        self.omega_max = float(cfg["omega_max"])
        self.kf = args.kf
        self.mass = args.mass
        self.I = (19.7e-6, 20.2e-6, 35.9e-6)
        self.km = 0.005964552
        r = 0.031
        self.pos = [(r, -r), (-r, -r), (-r, r), (r, r)]  # M1..M4 as in the SDF
        self.dirs = [1, -1, 1, -1]  # ccw, cw, ccw, cw
        self.cmd = [0.0] * 4
        self.omega = [0.0] * 4
        self.z = self.vz = 0.0
        self.roll = self.pitch = self.yaw = 0.0  # radians (ROS convention)
        self.w = [0.0, 0.0, 0.0]
        self.lock = threading.Lock()
        self.stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def wait_ready(self, t):
        return True

    def send_motors(self, m1, m2, m3, m4):
        with self.lock:
            self.cmd = [pm.pwm_to_omega(m, self.model, self.omega_hover,
                                        self.hover_cmd, self.omega_max)
                        for m in (m1, m2, m3, m4)]

    def _run(self):
        dt, tau = 0.001, 0.02
        nxt = time.monotonic()
        while not self.stop:
            with self.lock:
                for i in range(4):
                    self.omega[i] += (self.cmd[i] - self.omega[i]) * dt / tau
                F = [self.kf * w * w for w in self.omega]
                fz = sum(F)
                az = fz * math.cos(self.roll) * math.cos(self.pitch) / self.mass - GRAVITY
                tx = sum(p[1] * f for p, f in zip(self.pos, F))
                ty = -sum(p[0] * f for p, f in zip(self.pos, F))
                tz = -sum(d * self.km * f for d, f in zip(self.dirs, F))
                if self.z <= 0.0 and az <= 0.0:
                    self.z = self.vz = 0.0
                    self.w = [0.0, 0.0, 0.0]
                    self.roll = self.pitch = 0.0
                else:
                    self.vz += az * dt
                    self.z = max(0.0, self.z + self.vz * dt)
                    self.w[0] += tx / self.I[0] * dt
                    self.w[1] += ty / self.I[1] * dt
                    self.w[2] += tz / self.I[2] * dt
                    self.roll += self.w[0] * dt
                    self.pitch += self.w[1] * dt
                    self.yaw += self.w[2] * dt
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))

    def get_values(self):
        with self.lock:
            v = {
                "stateEstimate.x": 0.0, "stateEstimate.y": 0.0, "stateEstimate.z": self.z,
                "stateEstimate.vx": 0.0, "stateEstimate.vy": 0.0, "stateEstimate.vz": self.vz,
                "stateEstimate.roll": math.degrees(self.roll),
                "stateEstimate.pitch": -math.degrees(self.pitch),  # Crazyflie convention
                "stateEstimate.yaw": math.degrees(self.yaw),
                "gyro.x": math.degrees(self.w[0]), "gyro.y": math.degrees(self.w[1]),
                "gyro.z": math.degrees(self.w[2]), "pm.vbat": 4.2,
            }
            for i, w in enumerate(self.cmd):
                v[f"motor.m{i + 1}_rpm"] = w * 60 / (2 * math.pi)
            return v

    def close(self):
        self.stop = True


# ====================================================================== plumbing
class StateBuf:
    def __init__(self):
        self.d = {}
        self.t = 0.0
        self.lock = threading.Lock()

    def update(self, _ts, data, _lc):
        with self.lock:
            self.d = dict(data)
            self.t = time.monotonic()

    def get(self):
        with self.lock:
            return dict(self.d), self.t


def build_uri(args, script_model):
    driver_model = args.driver_model or script_model
    q = {
        "pwm_model": driver_model, "hover_cmd": f"{args.hover_cmd:g}",
        "odom": args.odom, "motors": args.motors, "mass": f"{args.mass:g}",
        "kf": f"{args.kf:g}", "state_hz": f"{args.state_hz:g}",
        "wait": f"{args.wait:g}", "twist": args.twist, "omega_max": f"{args.omega_max:g}",
    }
    if args.omega_hover:
        q["omega_hover"] = f"{args.omega_hover:g}"
    return "ros://crazyflie?" + "&".join(f"{k}={v}" for k, v in q.items()), driver_model


def parse_list(text, cast=float):
    return [cast(x) for x in text.split(",") if x.strip()]


def build_segments(args):
    """-> list of dicts: label, duration, and either fn(t)->(T,r,p,y) or pwm=[4]."""
    hov = args.hover_cmd
    seg = []
    ra, pa, ya = args.roll_demand, args.pitch_demand, args.yaw_demand
    if args.axis_test:
        T = args.axis_thrust or 1.04 * hov
        d = args.axis_demand
        seg.append(dict(label="settle", duration=0.3, fn=lambda t, T=T: (T, 0, 0, 0)))
        tau = args.axis_pulse
        # doublet: +D for tau, -D for 2*tau, +D for tau -> rate and angle return to ~0
        for axis in ("yaw", "roll", "pitch"):
            for sign, dur, measured in ((+1, tau, True), (-1, 2 * tau, True), (+1, tau, False)):
                dm = {"roll": 0, "pitch": 0, "yaw": 0}
                dm[axis] = sign * d
                seg.append(dict(label=f"{axis} {'+' if sign > 0 else '-'}{d:g}", duration=dur,
                                axis=(axis, sign) if measured else None,
                                fn=lambda t, T=T, dm=dm: (T, dm["roll"], dm["pitch"], dm["yaw"])))
            seg.append(dict(label="rest", duration=0.1, fn=lambda t, T=T: (T, 0, 0, 0)))
        return seg
    if args.pwm_steps:
        for p in parse_list(args.pwm_steps):
            seg.append(dict(label=f"pwm {p:g}", duration=args.step_seconds, pwm=[int(p)] * 4, cmd=None))
        return seg
    if args.ramp:
        a, b = parse_list(args.ramp)
        seg.append(dict(label=f"ramp {a:g}->{b:g}", duration=args.duration, ramp=(a, b),
                        fn=lambda t, a=a, b=b, D=args.duration: (a + (b - a) * min(t / D, 1.0), ra, pa, ya)))
        return seg
    for c in parse_list(args.steps or f"{hov:g}"):
        seg.append(dict(label=f"cmd {c:g}", duration=args.step_seconds, cmd=c,
                        fn=lambda t, c=c: (c, ra, pa, ya)))
    return seg


def slope(xs, ys):
    n = len(xs)
    if n < 3:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    den = sum((x - mx) ** 2 for x in xs)
    return None if den == 0 else sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den


# ====================================================================== run
def run(args):
    script_model = args.script_model or args.model
    uri, driver_model = build_uri(args, script_model)
    omega_hover = args.omega_hover or math.sqrt(args.mass * GRAVITY / (4 * args.kf))

    import rosdriver  # registers ros://  (before init_drivers)
    if args.fake:
        rosdriver._make_backend = lambda cfg: ToySim(
            {"omega_hover": cfg.get("omega_hover", omega_hover), "pwm_model": cfg["pwm_model"],
             "hover_cmd": cfg["hover_cmd"], "omega_max": cfg.get("omega_max", args.omega_max)}, args)
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from cflib.crtp.crtpstack import CRTPPacket

    cflib.crtp.init_drivers()
    segments = build_segments(args)
    matched = (driver_model == script_model)
    print(f"\nscript conversion : {script_model}\ndriver conversion : {driver_model}"
          f"{'' if matched else '   <-- MISMATCH (deliberate?)'}")
    print(f"hover command     : {args.hover_cmd:.0f}   omega_hover {omega_hover:.0f} rad/s")
    print(f"URI               : {uri}\n")

    cf = Crazyflie(rw_cache=os.path.join(HERE, "cache"))
    st = StateBuf()
    log = LogConfig(name="TestState", period_in_ms=10)
    for n in ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z", "stateEstimate.vx",
              "stateEstimate.vy", "stateEstimate.vz", "stateEstimate.roll", "stateEstimate.pitch",
              "stateEstimate.yaw", "gyro.x", "gyro.y", "gyro.z"]:
        log.add_variable(n, "FP16")

    csv_file = writer = None
    if args.csv:
        csv_file = open(args.csv, "w", newline="")
        writer = csv.writer(csv_file)
        writer.writerow(["t", "segment", "thrust", "roll_d", "pitch_d", "yaw_d", "pwm1", "pwm2", "pwm3",
                         "pwm4", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "gx", "gy", "gz"])

    def send(pwm):
        pk = CRTPPacket()
        pk.port = MOTOR_RAW_PORT
        pk.channel = 0
        pk.data = struct.pack("<HHHH", *[max(0, min(UINT16_MAX, int(p))) for p in pwm])
        cf.send_packet(pk)

    results, axis_results = [], []
    abort = None
    t_start = time.monotonic()
    with SyncCrazyflie(uri, cf=cf) as scf:
        try:
            cf.log.add_config(log)
            log.data_received_cb.add_callback(st.update)
            log.start()
            cf.param.set_value("motorPowerSet.enable", 1)
            end = time.monotonic() + args.wait
            while not st.get()[0] and time.monotonic() < end:
                time.sleep(0.01)
            if not st.get()[0]:
                raise RuntimeError("no state received")
            print(f"{'t':>6} {'segment':<18} {'thrust':>7} {'PWM1..4':>24} {'z':>6} {'vz':>6} "
                  f"{'roll':>6} {'pitch':>6} {'yaw':>6}")
            period = 1.0 / args.rate
            # idle spin-up, like the real script
            t_end = time.monotonic() + 0.5
            while time.monotonic() < t_end:
                send([IDLE_THRUST] * 4)
                time.sleep(period)
            t0 = time.monotonic()
            next_print = t0
            for s in segments:
                s_start = time.monotonic()
                samples = []
                gyro_acc = []
                while True:
                    now = time.monotonic()
                    ts = now - s_start
                    if ts >= s["duration"]:
                        break
                    if "pwm" in s:
                        pwm = list(s["pwm"])
                        thrust = float("nan")
                        dem = (0, 0, 0)
                    else:
                        thrust, rd, pd_, yd = s["fn"](ts)
                        dem = (rd, pd_, yd)
                        pwm = mix_to_pwm(thrust, rd, pd_, yd, script_model)
                    send(pwm)
                    d, tstate = st.get()
                    if now - tstate > 0.5:
                        abort = "state stream stopped"
                    elif d.get("stateEstimate.z", 0) > args.max_z:
                        abort = f"height {d['stateEstimate.z']:.2f} m > --max-z"
                    elif max(abs(d.get("stateEstimate.roll", 0)), abs(d.get("stateEstimate.pitch", 0))) > args.max_tilt:
                        abort = "tilt limit exceeded"
                    if abort:
                        break
                    samples.append((ts, d.get("stateEstimate.z", 0), d.get("stateEstimate.vz", 0)))
                    gyro_acc.append((ts, d.get("gyro.x", 0), d.get("gyro.y", 0), d.get("gyro.z", 0)))
                    if writer:
                        writer.writerow([f"{now - t0:.4f}", s["label"], thrust, *dem, *pwm] +
                                        [d.get(k, "") for k in ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
                                                                "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz",
                                                                "stateEstimate.roll", "stateEstimate.pitch",
                                                                "stateEstimate.yaw", "gyro.x", "gyro.y", "gyro.z")])
                    if now >= next_print:
                        print(f"{now - t0:6.2f} {s['label']:<18} {thrust:7.0f} "
                              f"{pwm[0]:6d}{pwm[1]:6d}{pwm[2]:6d}{pwm[3]:6d} "
                              f"{d.get('stateEstimate.z', 0):6.2f} {d.get('stateEstimate.vz', 0):6.2f} "
                              f"{d.get('stateEstimate.roll', 0):6.1f} {d.get('stateEstimate.pitch', 0):6.1f} "
                              f"{d.get('stateEstimate.yaw', 0):6.1f}")
                        next_print = now + 0.25
                    time.sleep(max(0.0, period - (time.monotonic() - now)))
                results.append((s, samples))
                if s.get("axis"):
                    win = [g for g in gyro_acc if g[0] > 0.15 * s["duration"]]
                    ch = {"roll": 1, "pitch": 2, "yaw": 3}[s["axis"][0]]
                    alpha = slope([g[0] for g in win], [g[ch] for g in win])
                    if alpha is not None:
                        axis_results.append((s["axis"][0], s["axis"][1], alpha))
                if abort:
                    print(f"\n!! ABORT: {abort}")
                    break
        except KeyboardInterrupt:
            abort = "Ctrl-C"
            print("\nInterrupted")
        finally:
            t_stop = time.monotonic() + 0.5
            while time.monotonic() < t_stop:
                send([0, 0, 0, 0])
                time.sleep(0.01)
            try:
                log.stop()
            except Exception:
                pass
            if csv_file:
                csv_file.close()

    # -------------------------------------------------------------- summary
    if axis_results:
        print("\nAxis test: angular acceleration produced by each demand (slope of the gyro during the pulse)")
        print("  expected from the mixer + SDF layout:  roll+ -> gyro.x rising | pitch+ -> gyro.y falling "
              "(nose up) | yaw+ -> gyro.z falling (clockwise)")
        ok_all = True
        for axis, sign, alpha in axis_results:
            want = {"roll": +1, "pitch": -1, "yaw": -1}[axis] * sign
            ok = (alpha * want > 20.0)
            ok_all &= ok
            print(f"  {axis:5s} {'+' if sign > 0 else '-'}   angular accel {alpha:9.0f} deg/s^2   "
                  f"expected sign {'+' if want > 0 else '-'}   {'PASS' if ok else 'FAIL'}")
        print("  -> " + ("all axes respond with the expected sign" if ok_all else
                         "at least one axis is reversed or too weak: check motor_map, spin directions, "
                         "twist= frame, and the SDF motor positions"))
    elif results:
        print("\nPer-segment summary (airborne segments give a measured thrust/weight = 1 + dvz/dt / g)")
        print(f"{'segment':<18} {'expected T/W':>12} {'measured T/W':>13} {'z end':>7} {'vz end':>7}")
        for s, samples in results:
            if not samples:
                continue
            settle = 0.3 * s["duration"]
            win = [(t, z, vz) for t, z, vz in samples if t >= settle]
            az = slope([w[0] for w in win], [w[2] for w in win])
            exp = (s["cmd"] / args.hover_cmd) if s.get("cmd") else float("nan")
            airborne = samples[-1][1] > 0.03 and (samples[-1][1] - samples[0][1]) > 0.01
            meas = f"{1 + az / GRAVITY:13.2f}" if (az is not None and airborne) else f"{'on ground':>13}"
            print(f"{s['label']:<18} {exp:12.2f} {meas} {samples[-1][1]:7.2f} {samples[-1][2]:7.2f}")
        print("\nIf expected != measured with a MATCHED conversion, the plant disagrees with the model "
              "(check omega_hover / mass / kf, or the motor plugin). If you used --driver-model different "
              "from --model, a gap is expected.")
    if abort:
        print(f"\n(run ended early: {abort})")
    if args.csv:
        print(f"\nlog written to {args.csv}")


def parse_args():
    p = argparse.ArgumentParser(description="Test the ros:// driver with hover commands and conversions",
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    g = p.add_argument_group("what to send (pick one; default: hold the hover command)")
    g.add_argument("--steps", help="comma list of thrust commands (0..65535 units), held --step-seconds each")
    g.add_argument("--ramp", help="A,B: ramp thrust command from A to B over --duration")
    g.add_argument("--pwm-steps", help="comma list of RAW PWM values sent to all motors (no conversion)")
    g.add_argument("--axis-test", action="store_true", help="short +/- roll, pitch, yaw pulses; checks directions")
    g.add_argument("--table", action="store_true", help="print the conversion tables and exit (no sim)")
    g.add_argument("--step-seconds", type=float, default=2.0)
    g.add_argument("--duration", type=float, default=5.0, help="ramp duration (s)")
    g.add_argument("--roll-demand", type=float, default=0.0, help="constant roll demand added during steps/ramp")
    g.add_argument("--pitch-demand", type=float, default=0.0)
    g.add_argument("--yaw-demand", type=float, default=0.0)
    g.add_argument("--axis-demand", type=float, default=2000.0, help="axis-test demand (thrust units)")
    g.add_argument("--axis-thrust", type=float, default=0.0, help="axis-test thrust (default 1.04 x hover)")
    g.add_argument("--axis-pulse", type=float, default=0.12, help="axis-test pulse length tau (s)")
    c = p.add_argument_group("conversion")
    c.add_argument("--model", choices=pm.SCRIPT_MODELS, default="cubic",
                   help="thrust->PWM conversion used by the script AND the driver (default cubic = host_pwm_position.py)")
    c.add_argument("--script-model", choices=pm.SCRIPT_MODELS, help="override the script-side model only")
    c.add_argument("--driver-model", choices=pm.DRIVER_MODELS, help="override the driver-side model only")
    c.add_argument("--hover-cmd", type=float, default=20905.0, help="thrust command that should hover")
    c.add_argument("--table-cmds", default="20000,28000,34000,36000,40000,48000,60000")
    s = p.add_argument_group("simulation")
    s.add_argument("--odom", default="/crazyflie/odom")
    s.add_argument("--motors", default="/motor_raw")
    s.add_argument("--twist", choices=("body", "world"), default="body")
    s.add_argument("--mass", type=float, default=0.0282, help="total mass kg (SDF body + 4 props)")
    s.add_argument("--kf", type=float, default=1.28192e-08, help="motorConstant from the SDF")
    s.add_argument("--omega-hover", type=float, default=0.0, help="override sqrt(M g / (4 kf))")
    s.add_argument("--omega-max", type=float, default=26180.0, help="for the 'direct' driver model")
    s.add_argument("--state-hz", type=float, default=250.0)
    s.add_argument("--wait", type=float, default=10.0, help="seconds to wait for odometry")
    s.add_argument("--fake", action="store_true", help="use a built-in toy simulator instead of ROS")
    r = p.add_argument_group("run")
    r.add_argument("--rate", type=float, default=250.0, help="command rate (Hz)")
    r.add_argument("--max-z", type=float, default=1.5)
    r.add_argument("--max-tilt", type=float, default=60.0, help="degrees")
    r.add_argument("--csv", help="write a CSV log of every tick")
    return p.parse_args()


def main():
    args = parse_args()
    if args.table:
        print_table(args)
        return
    run(args)


if __name__ == "__main__":
    main()