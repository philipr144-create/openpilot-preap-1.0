"""Low-priority stateless geometry worker, not a lateral controller."""
import json
import os
import tempfile
import time
from openpilot.selfdrive.controls.lib.city_turn_lane_control import CANDIDATE_PATH, candidate_for_plan
from openpilot.selfdrive.controls.lib.city_turn_plan import paired_turn_plan
from openpilot.selfdrive.controls.lib.turn_context import manual_turn_intent

DECISION_PATH='/dev/shm/nap_navigation_decision.json'


def _decision():
  try:
    with open(DECISION_PATH) as f:raw=f.read(4097)
    if len(raw)>4096:return None
    value=json.loads(raw)
    return value if isinstance(value,dict) else None
  except (OSError,ValueError,TypeError):return None


def _publish(value):
  name=None
  try:
    with tempfile.NamedTemporaryFile(mode='w',dir='/dev/shm',prefix='nap_city_geometry_',delete=False) as f:
      name=f.name
      json.dump(value,f,allow_nan=False,separators=(',',':'))
    os.replace(name,CANDIDATE_PATH)
  except (OSError,ValueError,TypeError):pass
  finally:
    if name:
      try:os.unlink(name)
      except FileNotFoundError:pass


def main():
  from cereal import messaging
  from openpilot.common.params import Params
  try:os.nice(15)
  except OSError:pass
  params=Params()
  sm=messaging.SubMaster(['modelV2','carState'],poll='modelV2')
  _publish({})
  while True:
    sm.update(100)
    if not sm.updated['modelV2']:continue
    now=time.monotonic()
    model=sm['modelV2'];cs=sm['carState']
    if not params.get_bool('NAPCityTurns') or not sm.all_checks(['modelV2','carState']):continue
    d=_decision();p=paired_turn_plan(d,model,now)
    if (not p or not manual_turn_intent(cs,d,model,now) or cs.steeringPressed or cs.brakePressed
        or not cs.canValid or cs.leftBlindspot or cs.rightBlindspot):continue
    try:r=candidate_for_plan(model,p,cs.vEgo,now)
    except (AttributeError,TypeError,ValueError,OverflowError,FloatingPointError):r=None
    if r is not None:_publish(r)


if __name__=='__main__':main()
