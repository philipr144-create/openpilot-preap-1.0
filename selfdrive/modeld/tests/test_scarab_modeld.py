import numpy as np

from cereal import log
import cereal.messaging as messaging
from openpilot.selfdrive.modeld.dmonitoringmodeld import (
  ModelState as DMModelState,
  get_driverstate_packet,
  parse_model_output as parse_dm_output,
  slice_outputs as slice_dm_outputs,
)
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg, fill_pose_msg
from openpilot.selfdrive.modeld.modeld import ModelState, get_action_from_model


class _FakeBuf:
  def __init__(self, n: int):
    self.data = np.zeros(n, dtype=np.uint8)


def test_scarab_model_state_inference_and_msgs():
  m = ModelState(1928, 1208, False)
  m.warmup()

  bufs = {
    'img': np.zeros(m.frame_copy_size, dtype=np.uint8),
    'big_img': np.zeros(m.frame_copy_size, dtype=np.uint8),
  }
  tfms = {'img': np.eye(3, dtype=np.float32), 'big_img': np.eye(3, dtype=np.float32)}
  desire = np.zeros(8, dtype=np.float32)
  desire[1] = 1.0

  out1 = m.run(bufs, tfms, {
    'desire_pulse': desire.copy(),
    'turn_desire_refresh': False,
    'traffic_convention': np.array([1.0, 0.0], dtype=np.float32),
    'action_t': np.array([0.35, 0.35], dtype=np.float32),
  })
  assert m.npy['desire'][1] == 1.0
  assert 'action' in out1
  assert out1['action'].shape == (1, 4)

  # Held desire without refresh is zeroed; with refresh it re-pulses turn index.
  m.run(bufs, tfms, {
    'desire_pulse': desire.copy(),
    'turn_desire_refresh': False,
    'traffic_convention': np.array([1.0, 0.0], dtype=np.float32),
    'action_t': np.array([0.35, 0.35], dtype=np.float32),
  })
  assert m.npy['desire'][1] == 0.0

  out3 = m.run(bufs, tfms, {
    'desire_pulse': desire.copy(),
    'turn_desire_refresh': True,
    'traffic_convention': np.array([1.0, 0.0], dtype=np.float32),
    'action_t': np.array([0.35, 0.35], dtype=np.float32),
  })
  assert m.npy['desire'][1] == 1.0
  assert np.all(np.isfinite(out3['action']))
  assert np.all(np.isfinite(out3['plan']))

  action = get_action_from_model(out3, log.ModelDataV2.Action(), 0.35, 0.35, 15.0)
  mv2 = messaging.new_message('modelV2')
  dmd = messaging.new_message('drivingModelData')
  odom = messaging.new_message('cameraOdometry')
  fill_model_msg(dmd, mv2, out3, action, PublishState(), 1, 1, 1, 0.0, 1000, 0.01, True, big=m.chestnut)
  fill_pose_msg(odom, out3, 1, 0, 1000, True)

  assert len(mv2.modelV2.roadEdges) == 2
  assert len(mv2.modelV2.laneLines) == 4
  assert len(mv2.modelV2.leadsV3) == 3
  assert not mv2.modelV2.big
  assert not dmd.drivingModelData.big
  assert np.isfinite(mv2.modelV2.action.desiredCurvature)
  assert np.isfinite(mv2.modelV2.action.desiredAcceleration)
  assert odom.valid


def test_dmonitoring_model_state_inference():
  dm = DMModelState(1928, 1208)
  out, exec_t = dm.run(_FakeBuf(dm.frame_buf_params[3]), np.zeros(3, dtype=np.float32), np.eye(3, dtype=np.float32))
  assert len(out) > 0
  assert exec_t >= 0.0
  parsed = parse_dm_output(slice_dm_outputs(out, dm.output_slices))
  parsed['raw_pred'] = b''
  msg = get_driverstate_packet(parsed, 1, 1000, exec_t, exec_t)
  assert msg.valid
