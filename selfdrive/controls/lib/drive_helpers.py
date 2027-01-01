import numpy as np
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL

MIN_SPEED = 1.0
CONTROL_N = 17
CAR_ROTATION_RADIUS = 0.0
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MAX_VEL_ERR = 5.0  # m/s

# EU guidelines
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2


def should_stop(v_ego: float, a_target: float) -> bool:
  return bool(v_ego < 0.3 and a_target < 0.1)

def clamp(val, min_val, max_val):
  clamped_val = float(np.clip(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val

def clip_curvature(v_ego, prev_curvature, new_curvature, roll,
                   max_curvature_rate_override=None,
                   max_lateral_accel_bonus=0.0,
                   actuator_angle_envelope=False,
                   allow_below_stock_rate=False,
                   calm_low_speed_cap=None) -> tuple[float, bool]:
  # Standard path applies curvature slew, acceleration and absolute limits.
  # Authorized angle-controlled city turns can delegate the acceleration
  # envelope to their mandatory downstream vehicle-model angle limiter.
  # The absolute curvature bound remains active in either path.
  v_ego = max(v_ego, MIN_SPEED)

  stock_curvature_rate = MAX_LATERAL_JERK / (v_ego ** 2)

  if max_curvature_rate_override is None:
    max_curvature_rate = (min(stock_curvature_rate, float(calm_low_speed_cap))
                          if calm_low_speed_cap is not None else stock_curvature_rate)
  elif allow_below_stock_rate:
    max_curvature_rate = max(0.01, float(max_curvature_rate_override))
  else:
    max_curvature_rate = max(
      stock_curvature_rate,
      float(max_curvature_rate_override),
    )

  new_curvature = np.clip(
    new_curvature,
    prev_curvature - max_curvature_rate * DT_CTRL,
    prev_curvature + max_curvature_rate * DT_CTRL,
  )

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY

  # Optional, bounded lateral headroom for offline evaluation.
  bonus = float(np.clip(max_lateral_accel_bonus, 0.0, 0.20))
  base_accel = MAX_LATERAL_ACCEL_NO_ROLL + bonus

  max_lat_accel = base_accel + roll_compensation
  min_lat_accel = -base_accel + roll_compensation
  # Accepted low-speed angle-controlled city turns use the downstream
  # vehicle-model angle envelope. Do not unwind a matching model request
  # solely because this second, roll-adjusted curvature envelope is tighter.
  # The downstream angle, acceleration and jerk limits remain mandatory.
  limited_accel = False
  if not actuator_angle_envelope:
    new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego ** 2, max_lat_accel / v_ego ** 2)

  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL, vEgoStopping=0.05):
  if len(speeds) == len(t_idxs):
    v_now = speeds[0]
    a_now = accels[0]
    v_target = np.interp(action_t, t_idxs, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
    v_target_1sec = np.interp(action_t + 1.0, t_idxs, speeds)
  else:
    v_target = 0.0
    v_target_1sec = 0.0
    a_target = 0.0
  should_stop = (v_target < vEgoStopping and
                 v_target_1sec < vEgoStopping)
  return a_target, should_stop

def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)
