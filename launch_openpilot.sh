#!/usr/bin/env bash

# Ensure WebRTC live streaming daemon is active
if ! systemctl is-active --quiet webrtcd.service; then
  cp /data/openpilot/webrtcd.service /run/systemd/system/
  systemctl daemon-reload
  systemctl restart webrtcd.service
fi

python3 /data/openpilot/mpp_writer.py &
exec ./launch_chffrplus.sh
