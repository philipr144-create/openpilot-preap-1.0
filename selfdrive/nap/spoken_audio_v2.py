"""Prepared optional speech, played by soundd's existing output stream."""
from pathlib import Path
import threading
import time
import wave
import numpy as np
from openpilot.selfdrive.nap.spoken_status_v2 import SERVICE, StatusPolicy, read_enabled


import json as _json
PHRASES = ('driver', 'lateral', 'longitudinal', 'assistance', 'steering_on',
           'steering_paused', 'speed_paused', 'off')
NAV_PROMPT_CLIPS = {
  'Driver, check blind spot.': 'nap_nav_blind_spot',
  'Driver, check blind spot. Ready to move right when you confirm.': 'nap_nav_blind_spot',
  'Driver, check blind spot. Ready to move left when you confirm.': 'nap_nav_blind_spot',
  'Preparing to slow and take the right exit.': 'nap_nav_exit_prep_right',
  'Preparing to slow and take the left exit.': 'nap_nav_exit_prep_left',
  'Taking the right exit now.': 'nap_nav_exit_commit_right',
  'Taking the left exit now.': 'nap_nav_exit_commit_left',
  'Guiding into the right turn.': 'nap_nav_city_turn_right',
  'Guiding into the left turn.': 'nap_nav_city_turn_left',
  'Shadow mode: would prepare right exit.': 'nap_nav_shadow_exit_right',
  'Shadow mode: would prepare left exit.': 'nap_nav_shadow_exit_left',
  'Preparing for right exit ahead.': 'nap_nav_exit_ahead_right',
  'Preparing for left exit ahead.': 'nap_nav_exit_ahead_left',
  'Move to the right lane when clear.': 'nap_nav_move_right',
  'Slowing down. Brake ready.': 'nap_nav_brake_alert',
  'Arriving now. Please take control.': 'nap_nav_arrived',
  'Off route. Driver has control.': 'nap_nav_off_route',
  'Driver took over.': 'nap_nav_override',
  'Signaling for the right turn ahead.': 'nap_nav_signal_right',
  'Signaling for the left turn ahead.': 'nap_nav_signal_left',
}

def resolve_nav_prompt_clip(prompt):
  """Resolve exact or dynamic engine voice prompts to pre-rendered nap_nav_*.wav clips."""
  if not prompt:
    return None
  hit = NAV_PROMPT_CLIPS.get(prompt)
  if hit:
    return hit
  low = str(prompt).strip().lower()
  if "arrived" in low:
    return "nap_nav_arrived"
  if "blind spot" in low or "mirror" in low:
    return "nap_nav_blind_spot"
  if "off route" in low:
    return "nap_nav_off_route"
  if "took over" in low or "override" in low:
    return "nap_nav_override"
  if "brake" in low or "slowing down" in low:
    return "nap_nav_brake_alert"
  if "move right" in low:
    return "nap_nav_move_right"
  if "exit" in low or "off ramp" in low or "fork" in low:
    return "nap_nav_exit_ahead_left" if "left" in low else "nap_nav_exit_ahead_right"
  if "left" in low and ("turn" in low or "signal" in low):
    return "nap_nav_signal_left"
  if "right" in low and ("turn" in low or "signal" in low):
    return "nap_nav_signal_right"
  return None

NAV_MAP_SNAPSHOT = Path('/dev/shm/nap_map_context.json')
CHIME_GAP = .45
MIN_SPEECH_VOLUME = .85
MAX_SPEECH_VOLUME = 1.00


class SpokenAudio:
  def __init__(self, basedir):
    self.policy = StatusPolicy()
    self.sock = None
    self.enabled = False
    self.playing = None
    self.callback_clip = None
    self.position = 0
    self.clips = {}
    self.nav_clips = {}
    self.nav_voice_enabled = False
    self._nav_pending_clip = None
    self._nav_last_seq = 0
    self._playing_is_nav = False
    self.failed = False
    self.allowed = False
    self.updated_at = float('-inf')
    self.quiet_until = 0.
    try:
      for name in PHRASES:
        with wave.open(str(Path(basedir) / 'selfdrive/assets/sounds' / ('nap_' + name + '.wav')), 'rb') as w:
          if w.getnchannels() != 1 or w.getsampwidth() != 2 or w.getframerate() != 48000 or w.getnframes() > 48000 * 4:
            raise ValueError('Unsupported speech clip')
          self.clips[name] = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768.
          if not len(self.clips[name]) or not np.all(np.isfinite(self.clips[name])):
            raise ValueError('Empty speech clip')
          if np.max(np.abs(self.clips[name])) > .901:
            raise ValueError('Speech clip exceeds prepared peak limit')
    except Exception:
      self.failed = True
      return
    # Optional Easy Trip nav-intent clips (missing clips never break Spoken Control Status).
    try:
      for _clip_name in set(NAV_PROMPT_CLIPS.values()):
        _p = Path(basedir) / 'selfdrive/assets/sounds' / (_clip_name + '.wav')
        if not _p.is_file():
          continue
        with wave.open(str(_p), 'rb') as w:
          if w.getnchannels() != 1 or w.getsampwidth() != 2 or w.getframerate() != 48000 or w.getnframes() > 48000 * 4:
            continue
          _buf = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768.
          if len(_buf) and np.all(np.isfinite(_buf)) and np.max(np.abs(_buf)) <= .901:
            self.nav_clips[_clip_name] = _buf
    except Exception:
      self.nav_clips = {}
    threading.Thread(target=self._settings, name='nap_speech_settings', daemon=True).start()

  def _settings(self):
    while True:
      self.enabled = read_enabled()
      try:
        raw = NAV_MAP_SNAPSHOT.read_text(encoding='utf-8')
        if len(raw) <= 65536:
          data = _json.loads(raw)
          et = data.get('easy_trip') if isinstance(data, dict) else None
          if isinstance(et, dict) and et.get('enabled') is True and et.get('voice_intent_enabled') is True:
            self.nav_voice_enabled = True
            seq = int(et.get('voice_prompt_seq') or 0)
            prompt = str(et.get('voice_prompt') or '')
            if seq > self._nav_last_seq:
              clip_name = resolve_nav_prompt_clip(prompt)
              if clip_name and clip_name in self.nav_clips:
                self._nav_last_seq = seq
                self._nav_pending_clip = clip_name
          else:
            self.nav_voice_enabled = False
            self._nav_pending_clip = None
        else:
          self.nav_voice_enabled = False
          self._nav_pending_clip = None
      except Exception:
        self.nav_voice_enabled = False
        self._nav_pending_clip = None
      time.sleep(.25)

  def cancel(self):
    self.playing = None
    self._playing_is_nav = False

  def update(self, sm, alert_active, chime_active=False):
    try:
      from cereal import messaging
      if self.failed:
        self.allowed = False
        self.sock = None
        self.policy.reset()
        self.cancel()
        return
      if not self.enabled and not self.nav_voice_enabled:
        self.allowed = False
        self.sock = None
        self.policy.reset()
        self.cancel()
        return
      now = time.monotonic()
      self.updated_at = now
      if self.enabled:
        if self.sock is None:
          self.sock = messaging.sub_sock(SERVICE, conflate=True, timeout=0)
        msg = messaging.recv_one_or_none(self.sock)
        if msg is not None:
          if not msg.valid or not self.policy.ingest(bytes(getattr(msg, SERVICE)), now):
            if not self._playing_is_nav:
              self.cancel()
      else:
        self.sock = None
        self.policy.reset()
        if self.playing is not None and not self._playing_is_nav:
          self.cancel()
      ss = sm['selfdriveState']
      fresh = (sm.seen['selfdriveState'] and sm.valid['selfdriveState']
               and 0 <= now - sm.recv_time['selfdriveState'] <= .5)
      consistent = self.policy.latest is not None and ss.enabled == self.policy.latest['engaged']
      quiet = (ss.alertSound.raw == 0 and ss.alertStatus.raw == 0
               and ss.alertSize.raw == 0 and not ss.alertType)
      # Only ordinary enable/user-disable chimes may defer a status. Any other
      # alert consumes the transition, so speech cannot replay it afterwards.
      benign = (chime_active and ss.alertStatus.raw == 0 and ss.alertSize.raw == 0
                and (not ss.alertType or ss.alertType.rsplit('/', 1)[-1] in ('enable', 'userDisable')))
      suppress = not fresh or not (quiet or benign) or (alert_active and not chime_active)
      if alert_active or suppress:
        self.quiet_until = max(self.quiet_until, now + CHIME_GAP)
      self.allowed = (consistent or (self.nav_voice_enabled and self._playing_is_nav) or (self.nav_voice_enabled and self._nav_pending_clip is not None)) and not suppress and not alert_active and quiet and now >= self.quiet_until
      phrase = self.policy.update(now, self.allowed, suppress=suppress)
      if not self.allowed or (not self._playing_is_nav and self.policy.latest is None):
        self.cancel()
      elif self.playing is not None and not self._playing_is_nav and self.policy.latest is not None and self.policy.state(self.policy.latest) != self.policy.stable:
        self.cancel()
      if phrase and self.enabled:
        if self.playing is None or self._playing_is_nav:
          self.playing = self.clips[phrase]
          self._playing_is_nav = False
      elif self.nav_voice_enabled and self._nav_pending_clip is not None and not suppress and not alert_active and quiet and now >= self.quiet_until:
        if self.playing is None:
          clip_name = self._nav_pending_clip
          self._nav_pending_clip = None
          if clip_name in self.nav_clips:
            self.playing = self.nav_clips[clip_name]
            self._playing_is_nav = True
    except Exception:
      # Optional audio must never stop critical alert processing.
      self.allowed = False
      self.cancel()
      self.policy.reset()
      self.sock = None
      self.failed = True

  def render(self, output, blocked, ambient_volume=0.):
    # Audio callback: prepared samples only; no I/O, sockets, locks or waits.
    now = time.monotonic()
    if blocked:
      # Include the queued output buffer before the post-chime quiet gap.
      self.quiet_until = max(self.quiet_until, now + len(output) / 48000. + CHIME_GAP)
    blocked = blocked or not self.allowed or not 0 <= now - self.updated_at <= .2 or now < self.quiet_until
    clip = self.playing if (self.enabled or (self.nav_voice_enabled and self._playing_is_nav)) and not blocked else None
    if clip is None:
      self.callback_clip = None
      self.position = 0
      if blocked:
        self.cancel()
      return
    if clip is not self.callback_clip:
      self.callback_clip = clip
      self.position = 0
    count = min(len(output), len(clip) - self.position)
    if count > 0:
      # Speech has its own floor; cabin-noise attenuation applies only once.
      volume = float(np.clip(ambient_volume if np.isfinite(ambient_volume) else MIN_SPEECH_VOLUME,
                             MIN_SPEECH_VOLUME, MAX_SPEECH_VOLUME))
      output[:count] = clip[self.position:self.position + count] * volume
      self.position += count
    if self.position >= len(clip) and self.playing is clip:
      self.playing = None
