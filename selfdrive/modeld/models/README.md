## Neural networks in openpilot
To view the architecture of the ONNX networks, you can use [netron](https://netron.app/)

## Driving Model (`driving_supercombo.onnx` - openpilot 1.0 Scarab)
Unified stateful end-to-end model combining vision encoding and temporal policy:
* `new_img`: 2 x 6 x 128 x 256 (YUV420 packed narrow + wide road frames from `driving_warp_*`)
* `desire`: 1 x 8 one-hot desire pulse
* `traffic_convention`: 1 x 2 right-hand / left-hand traffic vector
* `action_t`: 1 x 2 lateral and longitudinal lookahead delays (`[lat_action_t, long_action_t]`)
* recurrent state inputs/outputs (`state_pairs` swapped each step on-device)

### Driving Model output format
Refer to `slice_outputs` and `Parser.parse_outputs` in `selfdrive/modeld/parse_model_outputs.py`.

## Driver Monitoring Model (`dmonitoring_model.onnx`)
* Runs on `VISION_STREAM_DRIVER` (0.11.1 driver monitoring network) via `selfdrive/modeld/dmonitoringmodeld.py`.
