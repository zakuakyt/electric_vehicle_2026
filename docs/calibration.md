# Calibration and testing

## Bench checks

1. Support the chassis with the wheels clear of the bench. Keep drive power disconnected while checking the encoder and geometry.
2. At 115200 baud, send `z` to zero the count. Turn the encoder-linked wheels in the forward direction and send `p`. Counts and position should increase. If the sign is reversed, check A/B wiring or change `ENC_DIR`.
3. Verify that 1500 µs is neutral and that the ESC supports the expected forward and reverse behavior. With the chassis supported and the wheels clear, confirm that the motor turns in the expected direction. Set `MOTOR_DIR` to match.
4. Make sure pressing the button during a run or sending `x` sends the ESC to neutral. Allow room for coasting and keep the drive power disconnect accessible.

## Distance and course setup

- To calibrate `COUNTS_PER_M`, zero the count with `z`, roll the assembled vehicle straight through a measured distance, then read the count with `p`. Divide the positive count change by the measured distance in meters. Repeat over several wheel rotations and check repeatability. The default assumes 1200 counted edges per wheel revolution and an effective wheel diameter of 73.025 mm. The measured count includes the installed pulley ratio and the firmware's channel-A edge counting.
- Set `CAR_LENGTH_M` to the distance from the rear measuring point to the pusher face. With the bottle touching the pusher, set `BOTTLE_REFERENCE_OFFSET_M` to the distance from that face to the bottle measurement point, positive forward.
- Set `BOTTLE_START_M`, `FRONT_TARGET_M`, and `REAR_TARGET_M` for the measured course. Position the vehicle at its actual starting reference before every run. Starting a run automatically zeroes the encoder.
- Use `TARGET_TIME_S = 0` for a run without a scheduled start delay. For timed runs, the firmware accepts 10 through 20 seconds. Upload after changing the settings.

## First runs and tuning

Use a clear test lane and verify the bottle and rear finish positions with a tape measure. After the run, send `d` and compare the logged rear position with the tape measurement. If the distance disagrees, check the wheel scale, tire slip, belt engagement and loose hardware before adjusting speed.

| What you observe | What to inspect |
| --- | --- |
| No encoder counts during rolling | Encoder power, common ground, A/B wiring and pulley engagement |
| Stops short of pushing past the line | Actual bottle contact, pusher offset, encoder scale, forward coast behavior and any endpoint advance |
| Rear stop error changes across runs | Tire grip, axle friction, battery condition, coast tuning and correction attempts |
| Actual time exceeds the request | Predicted motion time, initial wait, stop reason and any endpoint corrections. The firmware never schedules a negative initial wait |
| EEPROM reports an interrupted run | Power loss or reset before the completed summary could be saved |

Record the course surface, battery setup, target distances, tape-measured bottle and rear positions, stop time and the saved serial output for each tuning run. Change one tuning value at a time to see its effect.
