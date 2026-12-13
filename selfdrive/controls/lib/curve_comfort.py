"""Bounded user presets for optional curve comfort; never a safety-limit override."""
from dataclasses import dataclass
import json
import os
from pathlib import Path
import tempfile

PROFILE_PATH = '/data/nap_curve_comfort.json'
PROFILE_NAMES = ('more', 'standard', 'mild')
DEFAULT_PROFILE = 'standard'


@dataclass(frozen=True)
class CurveComfort:
  name: str
  corner_lateral_accel: float
  map_lateral_accel: float
  corner_max_decel: float


PROFILES = {
  # corner_lateral_accel controls signaled city-turn CornerAssist.
  # map_lateral_accel controls ordinary Map Driving Assist curve speed.
  #
  # Ordered presets balanced for real traffic flow while remaining bounded.
  'more': CurveComfort('more', 1.6, 2.4, .6),
  'standard': CurveComfort('standard', 1.76, 3.0, .45),
  'mild': CurveComfort('mild', 1.92, 3.7, .3),
}


def comfort_for_personality(comfort, personality):
  """Scale optional curve comfort by longitudinal personality (0=Aggressive, 1=Standard, 2=Relaxed)."""
  p = int(getattr(personality, 'raw', personality)) if personality is not None else 1
  if p == 0:
    return CurveComfort(
      comfort.name,
      comfort.corner_lateral_accel * 1.15,
      comfort.map_lateral_accel * 1.18,
      comfort.corner_max_decel * 1.10,
    )
  if p == 2:
    return CurveComfort(
      comfort.name,
      comfort.corner_lateral_accel * 0.90,
      comfort.map_lateral_accel * 0.85,
      comfort.corner_max_decel * 0.90,
    )
  return comfort


def read_curve_comfort(path=PROFILE_PATH):
  try:
    with open(path) as stream:
      raw = stream.read(1025)
    data = json.loads(raw) if len(raw) <= 1024 else None
    name = data.get('profile') if isinstance(data, dict) else None
    if isinstance(name, str) and name in PROFILES:
      return PROFILES[name]
  except (OSError, ValueError, TypeError):
    pass
  return PROFILES[DEFAULT_PROFILE]


def write_curve_comfort(name, path=PROFILE_PATH):
  if not isinstance(name, str) or name not in PROFILES:
    raise ValueError('Unknown curve comfort preset')
  target = Path(path)
  temporary = None
  try:
    with tempfile.NamedTemporaryFile(mode='w', dir=target.parent, prefix=target.name+'.', delete=False) as stream:
      temporary = Path(stream.name)
      json.dump({'profile': name}, stream)
      stream.write('\n')
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(temporary, target)
  finally:
    if temporary is not None:
      temporary.unlink(missing_ok=True)


def road_curve_speed(curvature, comfort):
  """Absolute road-curve target shared by mapped and forward-model geometry.

  A fixed radius has a fixed speed, independent of measured or prior speed.
  These are optional comfort targets, not physical steering/braking limits.
  """
  import math
  if not math.isfinite(curvature) or not .0018 <= curvature <= .12:
    return None
  return math.sqrt(comfort.map_lateral_accel / curvature)
