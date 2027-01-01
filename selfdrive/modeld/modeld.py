#!/usr/bin/env python3
from collections.abc import Callable, Mapping
import base64
import gc
import json
import math
import os
import pickle
import time
from typing import cast

import numpy as np
from tinygrad.device import Buffer, Device
from tinygrad.dtype import DType, dtypes
from tinygrad.engine.jit import CapturedJit
from tinygrad.codegen.compile import lower_and_compile
from tinygrad.helpers import round_up
from tinygrad.tensor import Tensor
from tinygrad.uop.ops import UOp

import cereal.messaging as messaging
from cereal import car, log
from cereal.messaging import PubMaster, SubMaster
from msgq.visionipc import VisionIpcClient, VisionStreamType, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, should_stop, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.controls.lib.tap_lane_change import TapModel
from openpilot.selfdrive.controls.lib.turn_instruction_refresh import TurnInstructionRefresh
from openpilot.selfdrive.controls.lib.turn_steering_gate import matching_signal
from openpilot.selfdrive.controls.lib.turn_context import navigation_signal_matches
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState
from openpilot.selfdrive.modeld.helpers import MODELS_DIR, modeld_pkl_path, load_oob
from openpilot.selfdrive.modeld.navigation_desire import NavigationDesire, NavigationTurnLatch
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

PROCESS_NAME = "selfdrive.modeld.modeld"
SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float) -> log.ModelDataV2.Action:
  if 'action' not in model_output:
    plan = model_output['plan'][0]
    desired_accel, _ = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                           plan[:,Plan.ACCELERATION][:,0],
                                           ModelConstants.T_IDXS,
                                           action_t=long_action_t)
    desired_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                                plan[:,Plan.ORIENTATION_RATE][:,2],
                                                ModelConstants.T_IDXS,
                                                v_ego,
                                                lat_action_t)
  else:
    desired_accel = model_output['action'][0,1]
    desired_curvature = model_output['action'][0,0] / (max(2.5, v_ego))**2
  stop = should_stop(v_ego, desired_accel)
  desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)
  if v_ego > MIN_LAT_CONTROL_SPEED:
    desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, LAT_SMOOTH_SECONDS)
  else:
    desired_curvature = prev_action.desiredCurvature

  return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                desiredAcceleration=float(desired_accel),
                                shouldStop=bool(stop))


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


def input_view(buffer: Buffer, shape: tuple[int, ...], dtype: DType, offset: int) -> Tensor:
  view = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view, dtype)).reshape(shape)


def compile_copy(tensor: Tensor) -> Callable[[], Tensor]:
  fn, externs = Tensor.export(tensor)
  jit = CapturedJit(tensor, Tensor.compile(fn), externs, [], [], {})
  return lambda: jit([], {})


class ModelState:
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool = False):
    jits = load_oob(modeld_pkl_path(chestnut), chestnut)
    self.model_device = jits['input_specs']['new_img'][2]
    self.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype, _) in jits['input_specs'].items()}
    self.state_pairs = {name: f'next_{name}' for name in self.input_shapes if f'next_{name}' in jits['metadata']['output_shapes']}
    self.vision_input_names = ('img', 'big_img')
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.chestnut = chestnut

    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.cam_w, self.cam_h = cam_w, cam_h
    self.stride, self.uv_offset = stride, stride * y_height
    self.frame_copy_size = stride * (y_height + uv_height)
    self.pack_inputs()
    with open(MODELS_DIR / f'{"big_" if chestnut else ""}driving_warp_{cam_w}x{cam_h}_tinygrad.pkl', 'rb') as f:
      self.run_warp = pickle.load(f)['run']
    self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
    self.run_model = jits['run']
    self.run_model.captured._linear = lower_and_compile(self.run_model.captured._linear)
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in jits['output_specs'].items()}
    self.copy_outputs = compile_copy(self.outputs['outputs'].to('CPU'))
    self.parser = Parser()

  def pack_inputs(self) -> None:
    self.input_queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
                         for name, (shape, dtype) in self.input_shapes.items() if name in self.state_pairs}
    shapes = {'tfm': (2, 3, 3)} | {name: shape for name, (shape, _) in self.input_shapes.items()
                                   if name not in self.state_pairs and name != 'new_img'}
    npy_size = sum(round_up(math.prod(shape) * 4, 128) for shape in shapes.values())
    self.packed_input = np.zeros(npy_size + 2 * self.frame_copy_size, dtype=np.uint8)
    self.input_host = Tensor(self.packed_input, device='NPY')
    self.input_device = self.input_host.to(self.model_device)
    self.copy_inputs = compile_copy(self.input_device)
    self.copy_inputs()
    self.npy = {}
    offset = 0
    for name, shape in shapes.items():
      self.npy[name] = np.ndarray(shape, dtype=np.float32, buffer=self.packed_input, offset=offset)
      self.input_queues[name] = input_view(self.input_device._buffer(), shape, dtypes.float32, offset)
      offset += round_up(self.npy[name].nbytes, 128)
    self.frames = self.packed_input[npy_size:].reshape(2, self.frame_copy_size)
    self.warp_inputs = {'input_frame': input_view(self.input_device._buffer(), self.frames.shape, dtypes.uint8, npy_size),
                        'M_inv': self.input_queues.pop('tfm')}

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    return {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}

  def run(self, bufs: Mapping[str, VisionBuf | np.ndarray], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray]:
    for i, key in enumerate(self.vision_input_names):
      buf = bufs[key]
      if isinstance(buf, np.ndarray):
        np.copyto(self.frames[i], buf)
      elif buf.stride == self.stride and buf.uv_offset == self.uv_offset and len(buf.data) >= self.frame_copy_size:
        raw = np.frombuffer(buf.data, dtype=np.uint8, count=self.frame_copy_size)
        np.copyto(self.frames[i], raw)
      else:
        dst = self.frames[i]
        src = np.frombuffer(buf.data, dtype=np.uint8)
        y_dst = dst[:self.cam_h * self.stride].reshape(self.cam_h, self.stride)
        y_src = src[:self.cam_h * buf.stride].reshape(self.cam_h, buf.stride)
        y_dst[:, :self.cam_w] = y_src[:, :self.cam_w]
        uv_h = self.cam_h // 2
        uv_dst = dst[self.uv_offset:self.uv_offset + uv_h * self.stride].reshape(uv_h, self.stride)
        uv_src = src[buf.uv_offset:buf.uv_offset + uv_h * buf.stride].reshape(uv_h, buf.stride)
        uv_dst[:, :self.cam_w] = uv_src[:, :self.cam_w]
      self.npy['tfm'][i] = transforms[key]

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    new_desire = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    if inputs.get('turn_desire_refresh', False):
      # Only renew the currently selected turn; never manufacture a direction
      # or change lane-change pulses.
      new_desire[1:3] = inputs['desire_pulse'][1:3]
    self.npy['desire'][:] = new_desire
    self.prev_desire[:] = inputs['desire_pulse']
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['action_t']

    self.copy_inputs()
    self.input_queues['new_img'] = self.run_warp(**self.warp_inputs)
    self.run_model(output_buffers=self.outputs, **self.input_queues)
    if self.chestnut and (err := Device[cast(str, self.outputs['outputs'].device)].error_state.host.view(fmt='q')[0]):
      raise RuntimeError(f"chestnut failed with {err}")
    if after_enqueue is not None:
      after_enqueue()
    model_output = self.copy_outputs().numpy()[0]
    if self.chestnut and not np.all(np.isfinite(model_output)):
      raise RuntimeError("model output not finite")
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]
    outputs_dict = self.parser.parse_outputs(self.slice_outputs(model_output, self.output_slices))

    if SEND_RAW_PRED:
      outputs_dict['raw_pred'] = model_output.copy()
    return outputs_dict

  def warmup(self) -> None:
    dummy_frames = {k: np.zeros(self.frame_copy_size, dtype=np.uint8) for k in self.vision_input_names}
    eye = np.eye(3, dtype=np.float32)
    dims = {'desire_pulse': ModelConstants.DESIRE_LEN, 'traffic_convention': 2, 'action_t': 2}
    self.run(dummy_frames, dict.fromkeys(self.vision_input_names, eye), {k: np.zeros(v, dtype=np.float32) for k, v in dims.items()})
    self.packed_input[:] = 0
    for key in self.state_pairs:
      self.input_queues[key].assign(0).realize()
    self.prev_desire[:] = 0


def main(demo=False):
  cloudlog.warning("modeld init")
  gc.disable()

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

  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({cam_w} x {cam_h})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  st = time.monotonic()
  cloudlog.warning("loading model")
  model = ModelState(cam_w, cam_h, False)
  model.warmup()
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pm = PubMaster(["modelV2", "drivingModelData", "cameraOdometry"])
  sm = SubMaster(["deviceState", "carState", "roadCameraState", "liveCalibration", "driverMonitoringState",
                  "carControl", "controlsState", "liveDelay"], frequency=1 / DT_MDL)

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
  previous_nav_owner = False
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

    coordination_active = bool(DH.manual_turns_enabled)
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
    # Allow driver half-stalk one-tap lane changes during Easy Trip exit/merge/approach
    # windows (driver executes the shift since Pre-AP lacks blind-spot radar). Only hold
    # off tap lane changes while a nav city turn is physically rotating the car.
    nav_city_rotating = bool(
      nav_desire.city_bridge.accepted()
      and nav_desire.city_bridge.intent.physical_turn_started
    )
    tap_claimed_by_nav = nav_city_rotating and not tap_in_progress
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
      time.monotonic(), physical_direction=physical_direction)
    # Route presence is not active signal ownership. Reserve DesireHelper only
    # in a nav maneuver window, for an active nav request, or during rearm.
    suppress_manual = nav_city_rotating or nav_active or manual_rearm or nav_turn_blocked or nav_cleanup_guard > 0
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
      nav_sig_ok = (selection_source == 'navigation_city_turn'
                    and nav_desire.city_bridge.request is not None
                    and nav_desire.city_bridge.request.get('direction') == turn_direction
                    and navigation_signal_matches(sm['carState'], nav_desire.city_bridge.request, time.monotonic()))
      if not matching_signal(sm['carState'], turn_direction) and not nav_sig_ok:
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
    frame_dropped = vipc_dropped_frames > 0
    if frame_dropped:
      cloudlog.error(f"Dropped {vipc_dropped_frames} frames")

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
      valid=(not frame_dropped and selection_source == 'driver_desire_helper'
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
    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay
    inputs: dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'turn_desire_refresh': refresh_turn_instruction,
      'traffic_convention': traffic_convention,
      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),
    }

    mt1 = time.perf_counter()
    model_output = model.run(bufs, transforms, inputs)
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
                                      manual_turn_blocked=shared_intent.blocked,
                                      manual_turn_continuing=shared_intent.started is not None,
                                      manual_turn_phase=shared_intent.phase,
                                      manual_turn_reason=shared_intent.reason,
                                      city_turn_diagnostics=(shared_diag := shared_intent.diagnostics(time.monotonic(), DH.manual_turn_gates)),
                                      city_turn_plan=shared_turn)
    nav_desire.publish_diagnostics()
    # Persist exact lifecycle transitions in ordinary rlogs, including cases
    # where a passive server reader misses a short-lived sidecar frame.
    try:
      turn_trace = dict(shared_diag)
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

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego)
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen,
                     big=model.chestnut)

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
