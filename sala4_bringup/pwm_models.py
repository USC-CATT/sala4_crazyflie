#!/usr/bin/env python3
"""
PWM <-> thrust conversion models. No ROS, no cflib: importable anywhere.

Two sides have to agree, or the simulated thrust is wrong:

  SCRIPT side  (what host_pwm_position.py does):  thrust command -> PWM
      thrust_cmd_to_pwm(cmd, model)          model in SCRIPT_MODELS

  DRIVER side  (what the simulated plant does):   PWM -> rotor speed (rad/s)
      pwm_to_omega(pwm, model, ...)          model in DRIVER_MODELS

When both sides use the same model, rotor thrust ends up proportional to the
thrust command, and hover happens at cmd = hover_cmd:

      F_rotor = kf * omega^2 = (M g / N) * cmd / hover_cmd

Models
  quadratic  thrust = THRUST_MAX / SUPPLY_V^2 * v^2      (v = PWM/65535 * SUPPLY_V)
  cubic      the Crazyflie voltage -> thrust polynomial (what the stock
             host_pwm_position.py battery compensator inverts)
  linear     thrust = THRUST_MAX * PWM/65535             (no compensation, PWM = cmd)
  direct     (driver only) omega = PWM/65535 * omega_max, i.e. the old
             MotorRaw scaling, which ignores the thrust model entirely
"""

import math

UINT16_MAX = 65535.0
THRUST_MAX = 0.2
THRUST_MIN = 0.02136263065537499
SUPPLY_V = 4.2
V0 = -0.014058926705279723
V1 = 0.04265273261724981
V2 = 0.0018327760144017432
V3 = 0.0020576974784587178

SCRIPT_MODELS = ("quadratic", "cubic", "linear")
DRIVER_MODELS = ("quadratic", "cubic", "linear", "direct")


def _cbrt(x: float) -> float:
    return math.copysign(abs(x) ** (1.0 / 3.0), x)


def thrust_cmd_to_pwm(cmd: float, model: str, supply_v: float = SUPPLY_V) -> float:
    """Script side. Same logic as the battery compensator in host_pwm_position.py.
    Returns 0 below THRUST_MIN (the caller's cap stage then raises it to idle)."""
    if model not in SCRIPT_MODELS:
        raise ValueError(f"script model must be one of {SCRIPT_MODELS}")
    cmd = max(float(cmd), 0.0)
    if model == "linear":
        return cmd
    if supply_v < 2.0:
        return 0.0
    thrust = cmd / UINT16_MAX * THRUST_MAX
    if thrust < THRUST_MIN:
        return 0.0
    if model == "quadratic":
        return UINT16_MAX * math.sqrt(thrust / THRUST_MAX)
    # cubic: closed-form (Cardano) solution of V0 + V1 v + V2 v^2 + V3 v^3 = thrust
    p = -V2 / (3.0 * V3)
    q = p ** 3 + (V2 * V1 - 3.0 * V3 * (V0 - thrust)) / (6.0 * V3 * V3)
    r = V1 / (3.0 * V3)
    qrp = math.sqrt(q * q + (r - p * p) ** 3)
    v = _cbrt(q + qrp) + _cbrt(q - qrp) + p
    return UINT16_MAX * v / supply_v


def pwm_to_thrust_cmd(pwm: float, model: str) -> float:
    """Driver side, forward direction: which thrust command would have produced
    this PWM? (the inverse of thrust_cmd_to_pwm)"""
    if pwm <= 0.0:
        return 0.0
    if model == "linear":
        return float(pwm)
    v = min(pwm, UINT16_MAX) / UINT16_MAX * SUPPLY_V
    if model == "quadratic":
        thrust = THRUST_MAX / (SUPPLY_V * SUPPLY_V) * v * v
    elif model == "cubic":
        thrust = V0 + v * (V1 + v * (V2 + v * V3))
    else:
        raise ValueError("model must be quadratic, cubic or linear here")
    if thrust <= 0.0:
        return 0.0
    return thrust / THRUST_MAX * UINT16_MAX


def pwm_to_omega(
    pwm: float,
    model: str,
    omega_hover: float,
    hover_cmd: float = 36000.0,
    omega_max: float = 26180.0,
) -> float:
    """Driver side: rotor speed (rad/s) for a PWM value."""
    if model not in DRIVER_MODELS:
        raise ValueError(f"driver model must be one of {DRIVER_MODELS}")
    if model == "direct":
        return max(0.0, min(float(pwm), UINT16_MAX)) / UINT16_MAX * omega_max
    cmd_equiv = pwm_to_thrust_cmd(pwm, model)
    if cmd_equiv <= 0.0:
        return 0.0
    # rotor thrust ~ omega^2, anchored so that hover_cmd -> omega_hover
    return omega_hover * math.sqrt(cmd_equiv / hover_cmd)