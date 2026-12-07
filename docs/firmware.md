# Firmware reference

The sketch uses encoder counts for rear position and the change in counts for speed. The nominal 10 ms control loop filters velocity, generates a speed demand for the current segment and commands the ESC with feedforward, PI correction and slew limits.

## Run and position model

All positions are along the course, with the rear reference at zero when the run starts. Estimated bottle position during contact is rear position plus car length plus the signed bottle reference offset. The defaults put first contact at a rear position of **3.50 m** and the nominal forward endpoint at **10.52 m**.

| State ID | State | Behavior |
| ---: | --- | --- |
| 0 | `READY` | Idle at neutral |
| 1 | `WAIT_START` | Holds neutral for any calculated timing delay |
| 2 | `FORWARD` | Approaches the bottle, slows in the contact zone, pushes and slows for the endpoint |
| 3 | `STOP_FORWARD` | Coasts in neutral and checks the geometric pass. Allows one slow forward retry |
| 4 | `TURN_WAIT` | Confirms the vehicle is settled before reversing |
| 5 | `RETURNING` | Reverses toward the rear finish line |
| 6 | `STOP_FINAL` | Settles and checks rear error against 10 mm plus one encoder count |
| 7 | `PRECISION` | Attempts up to two low-speed rear position corrections for errors within 0.35 m |
| 8 | `ABORT_STOP` | Commands neutral and waits for motion to settle or the stop timeout |

The forward pass check requires an inferred clearance of at least 10 mm. The 20 mm planned margin provides room for coast variation. A physical measurement is needed to confirm bottle placement because the encoder measures the vehicle. Contact speed in the summary is peak raw vehicle speed in the configured contact window.

The time model estimates motion duration and uses the remaining time as a start delay. After a successful run the sketch can store a bias based on observed motion time. It reuses that bias only when a compatible saved configuration is found. A requested time is a target and can be missed if the motion itself takes longer.

## Serial commands

Use 115200 baud. Commands are case-insensitive. Set Serial Monitor to send a newline.

| Input | Action |
| --- | --- |
| `s` or physical button while idle | Arm a run after the three-second power-up delay |
| `x` or physical button while active | Request stop. The ESC goes to neutral and the vehicle can coast |
| `d` | Print the saved result and CSV samples |
| `c` | Clear saved timing learning while retaining the run record |
| `p` | Print current encoder count and rear position |
| `z` | Zero the encoder while idle |

## EEPROM and diagnostics

The Uno stores one run summary and up to 64 samples. Sampling starts at roughly 100 ms intervals. When the sample array fills, the sketch keeps every other sample and doubles the interval. A pending marker distinguishes an interrupted run. A completed record is checked with a CRC before it is displayed.

The CSV columns are `t_s,state,rear_mm,vel_mm_s,offset_us`. Time is relative to the start event. Position and velocity are signed, with positive forward. The pulse offset is signed relative to neutral. Use the summary for the finish reason, measured rear stop estimate, inferred bottle clearance, timing bias, and number of corrections.

The sketch can stop for late control updates, lack of encoder progress, movement in the wrong direction, sustained excessive speed, or a run timeout. A result may also report a stop timeout, failure to reach the geometric bottle pass, or failure to reach rear tolerance.
