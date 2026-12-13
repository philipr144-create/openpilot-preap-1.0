#!/usr/bin/env python3
import os
import json
import math
from openpilot.system.hardware import TICI
os.environ['DEV'] = 'QCOM' if TICI else 'CPU'
USBGPU = "USBGPU" in os.environ
if USBGPU:
  os.environ['DEV'] = 'AMD'
  os.environ['AMD_IFACE'] = 'USB'
from tinygrad.tensor import Tensor
import time
import pickle
import numpy as np
import cereal.messaging as messaging
from cereal import car, log
from pathlib import Path
from cereal.messaging import PubMaster, SubMaster
from msgq.visionipc import VisionIpcClient, VisionStreamType, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.tap_lane_change import TapModel
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState
from openpilot.common.file_chunker import read_file_chunked
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.navigation_desire import NavigationDesire, NavigationTurnLatch
from openpilot.selfdrive.controls.lib.turn_steering_gate import matching_signal
from openpilot.selfdrive.controls.lib.turn_instruction_refresh import TurnInstructionRefresh


PROCESS_NAME = "selfdrive.modeld.modeld"
SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')

VISION_PKL_PATH = Path(__file__).parent / 'models/driving_vision_tinygrad.pkl'
POLICY_PKL_PATH = Path(__file__).parent / 'models/driving_policy_tinygrad.pkl'
VISION_METADATA_PATH = Path(__file__).parent / 'models/driving_vision_metadata.pkl'
POLICY_METADATA_PATH = Path(__file__).parent / 'models/driving_policy_metadata.pkl'
MODELS_DIR = Path(__file__).parent / 'models'

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3

IMG_QUEUE_SHAPE = (6*(ModelConstants.MODEL_RUN_FREQ//ModelConstants.MODEL_CONTEXT_FREQ + 1), 128, 256)
assert IMG_QUEUE_SHAPE[0] == 30


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float) -> log.ModelDataV2.Action:
    plan = model_output['plan'][0]
    desired_accel, should_stop = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                                     plan[:,Plan.ACCELERATION][:,0],
                                                     ModelConstants.T_IDXS,
                                                     action_t=long_action_t)
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)

    desired_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                                plan[:,Plan.ORIENTATION_RATE][:,2],
                                                ModelConstants.T_IDXS,
                                                v_ego,
                                                lat_action_t)
    if v_ego > MIN_LAT_CONTROL_SPEED:
      desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, LAT_SMOOTH_SECONDS)
    else:
      desired_curvature = prev_action.desiredCurvature

    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                  desiredAcceleration=float(desired_accel),
                                  shouldStop=bool(should_stop))


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof

class InputQueues:
  def __init__ (self, model_fps, env_fps, n_frames_input):
    assert env_fps % model_fps == 0
    assert env_fps >= model_fps
    self.model_fps = model_fps
    self.env_fps = env_fps
    self.n_frames_input = n_frames_input

    self.dtypes = {}
    self.shapes = {}
    self.q = {}

  def update_dtypes_and_shapes(self, input_dtypes, input_shapes) -> None:
    self.dtypes.update(input_dtypes)
    if self.env_fps == self.model_fps:
      self.shapes.update(input_shapes)
    else:
      for k in input_shapes:
        shape = list(input_shapes[k])
        if 'img' in k:
          n_channels = shape[1] // self.n_frames_input
          shape[1] = (self.env_fps // self.model_fps + (self.n_frames_input - 1)) * n_channels
        else:
          shape[1] = (self.env_fps // self.model_fps) * shape[1]
        self.shapes[k] = tuple(shape)

  def reset(self) -> None:
    self.q = {k: np.zeros(self.shapes[k], dtype=self.dtypes[k]) for k in self.dtypes.keys()}

  def enqueue(self, inputs:dict[str, np.ndarray]) -> None:
    for k in inputs.keys():
      if inputs[k].dtype != self.dtypes[k]:
        raise ValueError(f'supplied input <{k}({inputs[k].dtype})> has wrong dtype, expected {self.dtypes[k]}')
      input_shape = list(self.shapes[k])
      input_shape[1] = -1
      single_input = inputs[k].reshape(tuple(input_shape))
      sz = single_input.shape[1]
      self.q[k][:,:-sz] = self.q[k][:,sz:]
      self.q[k][:,-sz:] = single_input

  def get(self, *names) -> dict[str, np.ndarray]:
    if self.env_fps == self.model_fps:
      return {k: self.q[k] for k in names}
    else:
      out = {}
      for k in names:
        shape = self.shapes[k]
        if 'img' in k:
          n_channels = shape[1] // (self.env_fps // self.model_fps + (self.n_frames_input - 1))
          out[k] = np.concatenate([self.q[k][:, s:s+n_channels] for s in np.linspace(0, shape[1] - n_channels, self.n_frames_input, dtype=int)], axis=1)
        elif 'pulse' in k:
          # any pulse within interval counts
          out[k] = self.q[k].reshape((shape[0], shape[1] * self.model_fps // self.env_fps, self.env_fps // self.model_fps, -1)).max(axis=2)
        else:
          idxs = np.arange(-1, -shape[1], -self.env_fps // self.model_fps)[::-1]
          out[k] = self.q[k][:, idxs]
      return out

class ModelState:
  inputs: dict[str, np.ndarray]
  output: np.ndarray
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self):
    with open(VISION_METADATA_PATH, 'rb') as f:
      vision_metadata = pickle.load(f)
      self.vision_input_shapes =  vision_metadata['input_shapes']
      self.vision_input_names = list(self.vision_input_shapes.keys())
      self.vision_output_slices = vision_metadata['output_slices']
      vision_output_size = vision_metadata['output_shapes']['outputs'][1]

    with open(POLICY_METADATA_PATH, 'rb') as f:
      policy_metadata = pickle.load(f)
      self.policy_input_shapes =  policy_metadata['input_shapes']
      self.policy_output_slices = policy_metadata['output_slices']
      policy_output_size = policy_metadata['output_shapes']['outputs'][1]

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)

    # policy inputs
    self.numpy_inputs = {k: np.zeros(self.policy_input_shapes[k], dtype=np.float32) for k in self.policy_input_shapes}
    self.full_input_queues = InputQueues(ModelConstants.MODEL_CONTEXT_FREQ, ModelConstants.MODEL_RUN_FREQ, ModelConstants.N_FRAMES)
    for k in ['desire_pulse', 'features_buffer']:
      self.full_input_queues.update_dtypes_and_shapes({k: self.numpy_inputs[k].dtype}, {k: self.numpy_inputs[k].shape})
    self.full_input_queues.reset()

    self.img_queues = {'img': Tensor.zeros(IMG_QUEUE_SHAPE, dtype='uint8').contiguous().realize(),
                       'big_img': Tensor.zeros(IMG_QUEUE_SHAPE, dtype='uint8').contiguous().realize()}
    self.full_frames : dict[str, Tensor] = {}
    self._blob_cache : dict[int, Tensor] = {}
    self.transforms_np = {k: np.zeros((3,3), dtype=np.float32) for k in self.img_queues}
    self.transforms = {k: Tensor(v, device='NPY').realize() for k, v in self.transforms_np.items()}
    self.vision_output = np.zeros(vision_output_size, dtype=np.float32)
    self.policy_inputs = {k: Tensor(v, device='NPY').realize() for k,v in self.numpy_inputs.items()}
    self.policy_output = np.zeros(policy_output_size, dtype=np.float32)
    self.parser = Parser()
    self.frame_buf_params : dict[str, tuple[int, int, int, int]] = {}
    self.update_imgs = None
    self.vision_run = pickle.loads(read_file_chunked(str(VISION_PKL_PATH)))
    self.policy_run = pickle.loads(read_file_chunked(str(POLICY_PKL_PATH)))

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    parsed_model_outputs = {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}
    return parsed_model_outputs

  def run(self, bufs: dict[str, VisionBuf], transforms: dict[str, np.ndarray],
                inputs: dict[str, np.ndarray], prepare_only: bool) -> dict[str, np.ndarray] | None:
    if self.update_imgs is None:
      for key in bufs.keys():
        w, h = bufs[key].width, bufs[key].height
        self.frame_buf_params[key] = get_nv12_info(w, h)
      warp_path = MODELS_DIR / f'warp_{w}x{h}_tinygrad.pkl'
      with open(warp_path, "rb") as f:
        self.update_imgs = pickle.load(f)

    for key in bufs.keys():
      ptr = bufs[key].data.ctypes.data
      yuv_size = self.frame_buf_params[key][3]
      # There is a ringbuffer of imgs, just cache tensors pointing to all of them
      cache_key = (key, ptr)
      if cache_key not in self._blob_cache:
        self._blob_cache[cache_key] = Tensor.from_blob(ptr, (yuv_size,), dtype='uint8')
      self.full_frames[key] = self._blob_cache[cache_key]
    for key in bufs.keys():
      self.transforms_np[key][:,:] = transforms[key][:,:]

    out = self.update_imgs(self.img_queues['img'], self.full_frames['img'], self.transforms['img'],
                           self.img_queues['big_img'], self.full_frames['big_img'], self.transforms['big_img'])
    self.img_queues['img'], self.img_queues['big_img'] = out[0].realize(), out[2].realize()
    vision_inputs = {'img': out[1], 'big_img': out[3]}

    if prepare_only:
      return None

    # Consume intent only on an evaluated frame. A dropped camera frame must
    # not swallow the rising edge before it reaches the policy input queue.
    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    new_desire = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    if inputs.get('turn_desire_refresh', False):
      # Only renew the currently selected turn; never manufacture a direction
      # or change lane-change pulses. prepare_only returned before this point.
      new_desire[1:3] = inputs['desire_pulse'][1:3]
    self.prev_desire[:] = inputs['desire_pulse']

    self.vision_output = self.vision_run(**vision_inputs).contiguous().realize().uop.base.buffer.numpy().flatten()
    vision_outputs_dict = self.parser.parse_vision_outputs(self.slice_outputs(self.vision_output, self.vision_output_slices))

    self.full_input_queues.enqueue({'features_buffer': vision_outputs_dict['hidden_state'], 'desire_pulse': new_desire})
    for k in ['desire_pulse', 'features_buffer']:
      self.numpy_inputs[k][:] = self.full_input_queues.get(k)[k]
    self.numpy_inputs['traffic_convention'][:] = inputs['traffic_convention']

    self.policy_output = self.policy_run(**self.policy_inputs).contiguous().realize().uop.base.buffer.numpy().flatten()
    policy_outputs_dict = self.parser.parse_policy_outputs(self.slice_outputs(self.policy_output, self.policy_output_slices))
    combined_outputs_dict = {**vision_outputs_dict, **policy_outputs_dict}
    if SEND_RAW_PRED:
      combined_outputs_dict['raw_pred'] = np.concatenate([self.vision_output.copy(), self.policy_output.copy()])

    return combined_outputs_dict


def main(demo=False):
  cloudlog.warning("modeld init")

  if not USBGPU:
    # USB GPU currently saturates a core so can't do this yet,
    # also need to move the aux USB interrupts for good timings
    config_realtime_process(7, 54)

  st = time.monotonic()
  cloudlog.warning("loading model")
  model = ModelState()
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({vipc_client_main.width} x {vipc_client_main.height})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  # messaging
  pm = PubMaster(["modelV2", "drivingModelData", "cameraOdometry"])
  sm = SubMaster(["deviceState", "carState", "roadCameraState", "liveCalibration", "driverMonitoringState", "carControl", "liveDelay"], frequency=1 / DT_MDL)

  publish_state = PublishState()
  params = Params()

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_RUN_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  live_calib_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan
  city_turn_plan = CityTurnPlan()
  from openpilot.selfdrive.controls.lib.turn_coordination import enabled as coordination_enabled
  coordination_last_read = -float("inf")
  coordination_active = False
  DH = DesireHelper()
  tap_model = TapModel(DH) if CP.carFingerprint == "TESLA_MODEL_S_PREAP" else None
  tap_lane_change_prob = 1.0
  last_manual_model = None
  last_manual_model_time = -float("inf")
  nav_desire = NavigationDesire()
  previous_nav_owner = True
  manual_rearm = False
  previous_nav_indicator = False
  nav_cleanup_guard = 0
  last_nav_decision = None
  nav_turn_latch = NavigationTurnLatch()
  turn_instruction_refresh = TurnInstructionRefresh()

  while True:
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                         extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    DH.refresh_city_turns(time.monotonic())

    coordination_now = time.monotonic()
    if coordination_now-coordination_last_read >= .1:
      incoming_coordination = (CP.carFingerprint == "TESLA_MODEL_S_PREAP" and coordination_enabled(params))
      if incoming_coordination != coordination_active:
        DH.manual_entry.suspend('COORDINATION_MODE_CHANGED')
        nav_desire.city_bridge.intent.suspend('COORDINATION_MODE_CHANGED')
        city_turn_plan.clear()
      coordination_active = incoming_coordination
      coordination_last_read = coordination_now
    DH.manual_entry.spatial_preview_enabled = coordination_active
    nav_desire.city_bridge.intent.spatial_preview_enabled = coordination_active
    driver_desire = DH.desire
    desire = driver_desire
    nav_inputs_valid = (sm.all_checks(['carState', 'carControl'])
                        and all(0 <= time.monotonic() - sm.logMonoTime[s] / 1e9 <= .5
                                for s in ('carState', 'carControl')))
    nav_window = nav_desire.claims_tap(prepare=True) if tap_model is not None else True
    # A tap already accepted by the model keeps ownership through its finish.
    tap_in_progress = (tap_model is not None and
                       (tap_model.phase in ('pending', 'active') or tap_model.signal_active))
    tap_claimed_by_nav = nav_window and not tap_in_progress
    tap_handled = tap_model.update(sm['carState'], sm['carControl'], nav_inputs_valid,
                                   tap_claimed_by_nav, tap_lane_change_prob) if tap_model is not None else False
    tap_signal_active = tap_model.signal_active if tap_model is not None else False
    physical_direction = tap_model.physical_direction if tap_model is not None else None
    driver_desire = DH.desire
    desire = driver_desire
    nav_request = nav_desire.update(sm['carState'], sm['carControl'], nav_inputs_valid,
                                    driver_desire_none=(desire == log.Desire.none),
                                    signal_owned_by_tap=tap_signal_active,
                                    physical_direction=physical_direction,
                                    model=last_manual_model,
                                    model_inputs_valid=(nav_inputs_valid and sm.all_checks(['liveCalibration'])
                                      and sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.calibrated
                                      and 0<=time.monotonic()-last_manual_model_time<=.15),
                                    city_enabled=DH.manual_turns_enabled,
                                    actual_curvature=(-math.tan(math.radians(sm['carState'].steeringAngleDeg)/CP.steerRatio)/CP.wheelbase
                                      if CP.steerRatio>0 and CP.wheelbase>0 else None))
    nav_owned = nav_desire.owns_blinker
    if previous_nav_owner and not nav_owned:
      manual_rearm = True
    if not sm['carState'].leftBlinker and not sm['carState'].rightBlinker:
      manual_rearm = False
    previous_nav_owner = nav_owned
    nav_active = nav_request != 'none'
    nav_indicator_active = nav_desire.indicator_request != 'none'
    if previous_nav_indicator and not nav_indicator_active:
      # Keep reflected cancellation pulses out of DesireHelper for one second.
      nav_cleanup_guard = 20
    if physical_direction in (1, 2):
      nav_cleanup_guard = 0  # A new real stalk action always wins immediately.
    elif nav_cleanup_guard:
      nav_cleanup_guard -= 1
    previous_nav_indicator = nav_indicator_active
    nav_turn_blocked = nav_turn_latch.update(
      nav_indicator_active, bool(sm['carState'].leftBlinker or sm['carState'].rightBlinker),
      time.monotonic())
    # Route presence is not active signal ownership. Reserve DesireHelper only
    # in a nav maneuver window, for an active nav request, or during rearm.
    suppress_manual = tap_claimed_by_nav or nav_active or manual_rearm or nav_turn_blocked or nav_cleanup_guard > 0
    if not suppress_manual and not tap_handled:
      now = time.monotonic()
      DH.update(sm['carState'], sm['carControl'].latActive, tap_lane_change_prob,
                manual_turn_direction=tap_model.manual_turn_direction if tap_model is not None else 0,
                manual_turn_request_valid=tap_model.request_valid if tap_model is not None else False,
                manual_turn_request_controller=tap_model.controller if tap_model is not None else None,
                physical_direction=tap_model.physical_direction if tap_model is not None else 0,
                model=last_manual_model,
                inputs_valid=(nav_inputs_valid and sm.all_checks(['liveCalibration'])
                              and sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.calibrated
                              and 0 <= now - last_manual_model_time <= .15),
                now=now,
                actual_curvature=(-math.tan(math.radians(sm['carState'].steeringAngleDeg) / CP.steerRatio) / CP.wheelbase
                                  if CP.steerRatio > 0 and CP.wheelbase > 0 else None))
      driver_desire = DH.desire
      desire = driver_desire
    selection_source = 'none'
    if nav_active:
      DH.suspend_for_navigation(sm['carState'])
      driver_desire = log.Desire.none
      desire = getattr(log.Desire, nav_request)
      selection_source = 'navigation'
    elif tap_handled:
      desire = DH.desire
      selection_source = 'tap_lane_change' if desire != log.Desire.none else 'tap_suppression'
    elif suppress_manual:
      DH.suspend_for_navigation(sm['carState'])
      driver_desire = log.Desire.none
      desire = log.Desire.none
      selection_source = ('manual_rearm' if manual_rearm else 'navigation_turn_latch'
                          if nav_turn_blocked else 'navigation_signal_cleanup'
                          if nav_cleanup_guard > 0 else 'navigation_wait')
    elif desire == log.Desire.none:
      desire = getattr(log.Desire, nav_request)
    else:
      selection_source = 'driver_desire_helper'
    if nav_desire.city_bridge.request is not None and not tap_handled:
      selection_source='navigation_city_turn'
    if desire in (log.Desire.turnLeft, log.Desire.turnRight) and not DH.manual_turns_enabled:
      desire = log.Desire.none
      selection_source = 'city_turn_disabled'
    if desire in (log.Desire.turnLeft, log.Desire.turnRight):
      turn_direction = 1 if desire == log.Desire.turnLeft else 2
      if not matching_signal(sm['carState'], turn_direction):
        desire = log.Desire.none
        selection_source = 'turn_blinker_gate'
    # Keep a location-free trace of intent arbitration for drive diagnosis.
    nav_decision = (selection_source, nav_request, nav_desire.decision.get('reason', ''),
                    nav_indicator_active, nav_inputs_valid)
    if nav_decision != last_nav_decision:
      cloudlog.info("NAV intent source=%s request=%s reason=%s signal=%s inputs_valid=%s",
                    *nav_decision)
      last_nav_decision = nav_decision
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["roadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    lat_delay = sm["liveDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    if CP.carFingerprint == "TESLA_MODEL_S_PREAP" and v_ego < 11.0:
      # liveDelay is calibrated at highway speeds (>= 15 m/s). Trim excessive
      # highway lookahead at low speed without inflating smaller live delays.
      low_delay = min(lat_delay, max(0.28, float(CP.steerActuatorDelay) + 0.18))
      delay_blend = max(0.0, min(1.0, (v_ego - 3.0) / (11.0 - 3.0)))
      lat_delay = low_delay + delay_blend * max(0.0, lat_delay - low_delay)
    if sm.updated["liveCalibration"] and sm.seen['roadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["liveCalibration"].rpyCalib, dtype=np.float32)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
      model_transform_main = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False).astype(np.float32)
      model_transform_extra = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics, True).astype(np.float32)
      live_calib_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)
    prepare_only = vipc_dropped_frames > 0
    if prepare_only:
      cloudlog.error(f"skipping model eval. Dropped {vipc_dropped_frames} frames")

    manual_turn_dir = DH.manual_turn_direction if DH.manual_turns_enabled else 0
    manual_sign = -1 if manual_turn_dir == 1 else 1
    manual_curv = getattr(getattr(last_manual_model, 'action', None), 'desiredCurvature', 0.0)
    actively_turning = (
      manual_turn_dir in (1, 2)
      and math.isfinite(manual_curv)
      and manual_sign * manual_curv >= TurnInstructionRefresh.MAX_ACTIVE_REFRESH_CURVATURE
    )
    refresh_turn_instruction = turn_instruction_refresh.update(
      manual_turn_dir,
      tap_model.controller if tap_model is not None else None,
      valid=(not prepare_only and selection_source == 'driver_desire_helper'
             and DH.manual_turn_command_active and all(DH.manual_turn_gates.values())
             and 0 <= time.monotonic()-last_manual_model_time <= .15),
      waiting=DH.manual_entry.queue_waiting and DH.manual_entry.phase == 'ARMED',
      speed=v_ego, now=time.monotonic(), actively_turning=actively_turning,
      phase=DH.manual_entry.phase, physical_turn_started=DH.manual_entry.physical_turn_started)
    if refresh_turn_instruction:
      cloudlog.info('NAP_TURN_INSTRUCTION_REFRESH frame=%s direction=%s waiting=%s curv=%.5f phase=%s physical_started=%s version=2',
                    meta_main.frame_id, manual_turn_dir,
                    bool(DH.manual_entry.queue_waiting and DH.manual_entry.phase == 'ARMED'),
                    float(manual_curv) if math.isfinite(manual_curv) else 0.0,
                    DH.manual_entry.phase, DH.manual_entry.physical_turn_started)

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    inputs:dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'turn_desire_refresh': refresh_turn_instruction,
      'traffic_convention': traffic_convention,
    }

    mt1 = time.perf_counter()
    model_output = model.run(bufs, transforms, inputs, prepare_only)
    # Report the actual selection used in this inference, not just the nav adapter.
    desire_names = {getattr(log.Desire, name): name for name in
                    ('none', 'turnLeft', 'turnRight', 'laneChangeLeft', 'laneChangeRight', 'keepLeft', 'keepRight')}
    selected_name = desire_names.get(desire, 'unknown')
    signal_owner = ('driver' if physical_direction in (1, 2)
                    or (selection_source == 'driver_desire_helper' and DH.manual_turn_command_active)
                    or (DH.manual_turn_direction in (1,2)
                        and DH.manual_turn_gates.get('direction_authorized') is True
                        and DH.manual_turn_gates.get('matching_blinker') is True
                        and tap_model is not None and tap_model.request_valid)
                    else 'navigation' if nav_desire.indicator_request != 'none'
                    else 'tap' if tap_signal_active else 'none')
    nav_turn=nav_desire.decision.get('navigation_turn') or {}
    nav_lease=nav_turn.get('request')
    navigation_city=isinstance(nav_lease,dict) and selection_source=='navigation_city_turn'
    if navigation_city:
      signal_owner='navigation'
    shared_intent=nav_desire.city_bridge.intent if navigation_city else DH.manual_entry
    shared_turn = city_turn_plan.update(
      intent=shared_intent, model=last_manual_model, cs=sm['carState'], now=time.monotonic(),
      enabled=DH.manual_turns_enabled,
      inputs_valid=(nav_inputs_valid and model_output is not None
                    and 0 <= time.monotonic()-last_manual_model_time <= .15
                    and (navigation_city or all(v for k,v in DH.manual_turn_gates.items() if k!='lateral_active'))
                    and (sm['carControl'].latActive
                         or -.1 <= sm['carState'].vEgo <= .3 and shared_intent.phase=='ARMED')),
      controller=nav_lease['controller']+nav_lease['key'] if navigation_city else tap_model.controller if tap_model is not None else None,
      direction=nav_lease['direction'] if navigation_city else DH.manual_turn_direction,
      owner=signal_owner, request=nav_lease if navigation_city else None)
    if coordination_active:
      shared_turn['coordination_version'] = 1
    nav_desire.record_model_selection(selected_name, selection_source, model_output is not None,
                                      meta_main.frame_id, signal_owner=signal_owner,
                                      tap_enabled=tap_model.enabled if tap_model is not None else False,
                                      tap_status=tap_model.status if tap_model is not None else 'unavailable',
                                      tap_signal_active=tap_signal_active,
                                      manual_turn_direction=DH.manual_turn_direction,
                                      city_turns_enabled=DH.manual_turns_enabled,
                                      manual_turn_blocked=DH.manual_entry.blocked,
                                      manual_turn_continuing=DH.manual_entry.started is not None,
                                      manual_turn_phase=DH.manual_entry.phase,
                                      manual_turn_reason=DH.manual_entry.reason,
                                      city_turn_diagnostics=shared_intent.diagnostics(time.monotonic(), DH.manual_turn_gates),
                                      city_turn_plan=shared_turn)
    nav_desire.publish_diagnostics()
    # Persist exact lifecycle transitions in ordinary rlogs, including cases
    # where a passive server reader misses a short-lived sidecar frame.
    try:
      turn_trace = shared_intent.diagnostics(time.monotonic(), DH.manual_turn_gates)
      turn_trace['city_turn_plan'] = shared_turn
      turn_trace.update(inference_frame=int(meta_main.frame_id), final_desire=selected_name,
                        source=selection_source, owner=signal_owner, evaluated=model_output is not None)
      trace_key = (shared_turn.get('id'), shared_turn.get('phase'), shared_turn.get('geometry_status'),
                   turn_trace['phase'], turn_trace['reason'], selected_name, selection_source,
                   signal_owner, turn_trace['blocked'],
                   turn_trace.get('authorization_trace', {}).get('direction_retained'),
                   turn_trace.get('authorization_trace', {}).get('raw_classified_direction'))
      if trace_key != getattr(DH, '_last_turn_trace', None):
        cloudlog.info('NAP_CITY_TURN %s', json.dumps(turn_trace, allow_nan=False))
        DH._last_turn_trace = trace_key
    except (ValueError, TypeError, AttributeError):
      pass
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')

      action = get_action_from_model(model_output, prev_action, lat_delay + DT_MDL, long_delay + DT_MDL, v_ego)
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen)

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      tap_lane_change_prob = lane_change_prob
      last_manual_model = modelv2_send.modelV2.as_reader()
      last_manual_model_time = time.monotonic()
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, live_calib_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
    last_vipc_frame_id = meta_main.frame_id


if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
