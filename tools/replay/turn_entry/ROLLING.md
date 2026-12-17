# Rolling city turn review

Offline work against the openpilot-preap checkpoint 0294af1322813f6bf201dce0990a4717a5dc99cb. No deployment. The code is an experimental branch. The installed vehicle revision and any local modifications were not verified.

## What changed

The controls change preserves a geometry reduction in the same direction and on the same tick before clip_curvature. Dynamic tracking and the 100 ms dip hold could previously restore a tighter request. In a synthetic 5 m/s rolling right with a model edge at 1.30 m the tracking stage raised 0.027347 to 0.032817 per metre. The corrected pre-clip request is 0.027347. A separate test caught a 0.06 hold replacing a 0.008 entry request. Both regressions failed before the correction. Tracking remains available when the entry limit does not bind. The limit clears each tick. The geometry code exempts launches it identified as stopped, driver presses, opposite steering and unwind. Final actuator limits, the 100 ms hold duration, model refresh, Wide Turns, and longitudinal logic are unchanged.

The existing geometry did not reduce the recorded model requests before any of the three interventions in a partial replay. Therefore the new guard alone did not correct the reported turns. The same held for two comparison windows without a steering press. Model requests were held at 10 ms steps using recorded speed, steering and indicators. The calculation assumed city intent, tested zero curvature and steering-angle approximations, and lacked synchronized live road-edge coordinates. This tests whether the guard could engage under those assumptions. It cannot reconstruct the actual car trajectory.

## Alternative profile in replay only

select_rolling_entry in planner.py moves some yaw from the early to the later part of the first curvature rise. The weights use predicted travel distance. It preserves total nominal rotation and the original peak and unwind. The first clear profile wins, starting with the original. It checks a buffered rectangle, both boundaries, receiving lane, command limits and a supplied steering response. None means there is no verified proposal. It never calls controlsd.

The five local forecasts are derived from December 16 model position and yaw samples over 5.5 s, interpolated every 100 ms. Speed is change in path length divided by time. Curvature is change in yaw divided by path length. Segment and sample seconds are 7 at 28.952, 33 at 1.901, 34 at 12.550, 19 at 33.702 and 24 at 6.401. No GPS, images or identifiers are included. The test assumes rear-axle motion and treats the forecasts as hypothetical curvature inputs. It does not recover the true position reference or predict feedback and replanning.

| Synthetic scenario | Left | First right | Second right | Comparison 1 | Comparison 2 |
|---|---|---|---|---|---|
| Ample room, zero lag | Original | Original | Original | Original | Original |
| Inside pinch, zero or 100 ms lag | Adjusted | Adjusted | None | Adjusted | None |
| Inside pinch, 200 ms lag | None | None | None | None | None |
| Inside pinch, narrow outside, all three lags | None | None | None | None | None |
| Unverified boundaries | None | None | None | None | None |

The inside pinch is an artificial 5 cm intrusion into the buffered vehicle envelope at 1.5 s. The nominal outer allowance is 2.1 m, reduced to 1.25 m for the narrow test. The footprint extends 3.889 m forward and 1.081 m aft, half-width 1.095 m, with an illustrative 0.15 m buffer. A pure delay tests sensitivity. Neither these assumptions nor the synthetic boundaries establish real-world clearance. Vehicle use would require validated lane and curb boundaries, measured actuator response, a verified reference frame, closed-loop simulation and controlled validation.

## Checks

The offline run passed 51 focused tests covering geometry, turn integration, tracking, refresh, the pipeline before final clipping, and both replay planners. It used isolated substitutes for realtime constants, device parameters and logging. No full openpilot build, hardware, CAN or road test was performed.

Run the standalone replay subset from the review bundle root with Python 3.10 or newer.

    python3 -B -m unittest discover -s turn_entry -t . -v
