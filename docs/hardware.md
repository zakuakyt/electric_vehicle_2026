# Hardware and assembly

## Components

| Component | Role and identification |
| --- | --- |
| ELEGOO Uno R3 | Runs the AVR sketch and stores the last run in EEPROM |
| Motor and bidirectional ESC | Motor drives the geared axle through the printed gear train. ESC must support neutral and both directions for this sketch |
| Two-channel rotary encoder | Measures axle motion through the belt and pulleys on the opposite end of the chassis |
| Four wheels, axle shafts and shaft collars | Support the chassis and locate the wheels and axle hardware |
| Perforated rails and printed chassis pieces | Join the axle assemblies and support the electronics and bottle pusher |
| Momentary pushbutton | Starts an idle vehicle and requests a stop during a run |
| Battery holder and wiring | Provide power to the build. Confirm cell chemistry, voltage, current ratings and ESC power wiring from the installed parts |

Exact part numbers, gear tooth counts, print material and electrical ratings should be recorded from the physical build.

## Uno connections

| Uno pin | Signal | Firmware behavior |
| --- | --- | --- |
| D2 | Encoder A | Internal pull-up, interrupt on both edges of channel A |
| D3 | Encoder B | Internal pull-up, sampled with A to determine direction |
| D9 | ESC signal | Servo-library pulse output. Default neutral is 1500 µs |
| D12 | Start/stop button | Internal pull-up. Switch closes to ground, with 30 ms debounce |
| D13 | Status LED | Driven by the sketch |

Connect signal grounds to a common reference. Check the encoder's supply voltage and output type, and the ESC's signal and power requirements, using the labels or manuals for the installed parts. Route motor power through the ESC and keep it off the Uno's I/O pins. The sketch defines nominal endpoints of 1000 and 2000 µs and limits commanded throttle to 80% of the corresponding neutral-to-endpoint range.

## Assembly and photo notes

- **Assembled vehicle, angled view.** The green wheels, white chassis pieces, visible gear train, controller, wiring and blue pushbutton are shown together.
- **Assembled vehicle, overhead.** The geared motor end and the belt-linked encoder end are both visible. Use this view to trace the mechanical paths and electronics placement.
- **Work-in-progress chassis.** The photo shows the perforated rails, printed axle mounts and center plate, motor and encoder mounting, and wheels off the chassis.
- **CAD assembly.** The top view shows the wheel and axle layout, rails and gear mesh. Use the original CAD model to obtain dimensions and export parts.
- **Slicer preview.** A chassis section appears on a textured PEI build plate with supports. Confirm filament, orientation, and print settings from the slicer project before reproducing it.

With power disconnected, check that the axles turn freely, the collars hold their positions, and the gears mesh without binding. Verify that the encoder belt tracks cleanly and that wiring stays clear of the gears, belt, and wheels. Measure from the actual rear reference point to the pusher face with the chassis assembled.
