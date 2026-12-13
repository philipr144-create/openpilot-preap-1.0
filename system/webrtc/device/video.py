import asyncio
import time

import av
from teleoprtc.tracks import TiciVideoStreamTrack

from cereal import messaging
from openpilot.common.realtime import DT_MDL, DT_DMON


class LiveStreamVideoStreamTrack(TiciVideoStreamTrack):
  camera_to_sock_mapping = {
    "driver": "livestreamDriverEncodeData",
    "wideRoad": "livestreamWideRoadEncodeData",
    "road": "livestreamRoadEncodeData",
  }

  def __init__(self, camera_type: str):
    dt = DT_DMON if camera_type == "driver" else DT_MDL
    super().__init__(camera_type, dt)

    # H.264 P frames depend on earlier packets: never conflate encoded data.
    self._sock = messaging.sub_sock(self.camera_to_sock_mapping[camera_type], conflate=False)
    self._pts = 0
    self._t0_ns = None
    self._last_encode_id = None
    self._awaiting_keyframe = True

  async def recv(self):
    while True:
      msg = messaging.recv_one_or_none(self._sock)
      if msg is None:
        await asyncio.sleep(0.005)
        continue
      evta = getattr(msg, msg.which())
      idx = evta.idx
      encode_id = int(idx.encodeId)
      if self._last_encode_id is not None and encode_id != self._last_encode_id + 1:
        self._awaiting_keyframe = True
      self._last_encode_id = encode_id
      capture_ns = int(idx.timestampSof)
      # Drop a stale GOP as a whole; never deliver a fresh P frame without its refs.
      age_ns = time.monotonic_ns() - capture_ns
      if capture_ns <= 0 or age_ns < 0 or age_ns > 300_000_000:
        self._awaiting_keyframe = True
        continue
      keyframe = bool(int(idx.flags) & 8)  # V4L2_BUF_FLAG_KEYFRAME
      if self._awaiting_keyframe and not keyframe:
        continue
      self._awaiting_keyframe = False
      if self._t0_ns is None:
        self._t0_ns = capture_ns
      packet = av.Packet(evta.header + evta.data)
      packet.time_base = self._time_base
      packet.pts = ((capture_ns - self._t0_ns) * self._clock_rate) // 1_000_000_000
      self._pts = packet.pts
      self.log_debug("track sending frame %d", self._pts)
      return packet

  def codec_preference(self) -> str | None:
    return "H264"
