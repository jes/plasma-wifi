# Contour probing in plasma-wifi

**CAM postprocessor handoff.** Use this format to request contour probing in plasma-wifi.

## Request a contour probe

Emit `(PW_PROBE_CONTOUR STEP_MM=50)` on a line by itself after the torch-on sequence (`M3`, any `G4` pierce dwell, and any auxiliary output commands), before the first cut-height or XY cut move. Put the pierce Z move on its own line before `M3`. Plasma-wifi reads the marker before Run, so the probe pass still happens with the torch off and the preceding pierce Z is compensated. Files that put the marker between the XY approach and the pierce Z move are also accepted. Replace `50` with the maximum distance between samples along this contour. Use a positive number in millimetres, such as `50` or `12.5`. The parameter stays in millimetres even if the file uses inch units.

Emit one request per contour. Keep the normal pierce height, torch ignition, dwell, cut height, feeds, lead-in, toolpath, lead-out, and torch-off commands in the file. Put `M3` and `M5` on their own lines. To mark the end explicitly, emit `(PW_END_CONTOUR)` after the final cut move, then emit `M5` as the next command. A marker immediately after that `M5` is also accepted. If the marker is omitted, the first `M5` after `M3` ends the contour. Keep the retract and move to the next contour outside that boundary.

These are plasma-wifi comments. The post does not need to generate probe moves, set Z zero from a probe result, or emit a program pause. Emit the comments exactly as shown. A file can contain both marked and unmarked contours. Put auxiliary M commands such as `M64 P0` and `M65 P0` on their own lines. Plasma-wifi leaves them in the cutting program and does not send them during the probe pass.

Before any motion, declare `G20` or `G21`, `G90`, `G54`, `G94`, and `G17`. Use programmed Z heights measured from the nominal plate surface at Z0. Mark only contours whose pierce point and cutting path are over solid stock before cutting. Use XY `G1`, `G2`, or `G3` for the cutting path. Use separate XY and Z rapids, and give the pierce approach both X and Y words even if one axis stays still. Every ignition in a probing job needs an explicit pierce Z after the XY approach. Use a single work origin throughout the file. Probing jobs reject coordinate changes, machine-coordinate moves, and unsupported motion commands.

## Example

The dimensions, heights, feed, and dwell below illustrate placement of the comments. Use the CAM process values for the actual job.

```gcode
G21 G90 G17 G94 G54
M5
G0 Z12
G0 X25 Y25
G0 Z3
M3 S1
G4 P0.5
(PW_PROBE_CONTOUR STEP_MM=50)
G1 Z1.5 F500
G1 X145 Y25 F1200
G1 X145 Y85
G1 X25 Y85
G1 X25 Y25
(PW_END_CONTOUR)
M5
G0 Z12
M30
```

## What Run does

- Opening or reloading a file with valid requests turns **Probe contours** on for that file. Opening the file does not move the machine. Set up the probe in **Settings → Contour probing**, reference the machine Z, then select **Machine Z reference established** beside the job’s probing toggle. A reset or reconnect clears that confirmation. The operator can turn probing off before Run and use the original CAM heights.
- With probing on, **Run** first measures all marked contours with the torch commanded off. Plasma-wifi samples the pierce point and endpoints and spaces the remaining samples along the XY toolpath, including arcs and lead moves. It retracts to the configured probe travel Z before moving to the next sample.
- Plasma-wifi interpolates surface height along each contour, then adds that measured surface height to the CAM's programmed pierce and cut heights. It divides lines and arcs where the height slope changes, and preserves the CAM's torch sequence. The app raises to the configured travel height before torch-off XY rapids, checks generated Z targets against the configured range, then uploads and verifies `plasma-probed.nc` before starting the cut as part of the same Run.
- Invalid markers, unsupported motion in a marked contour, an unconfigured probe, a missed contact, a probe that fails to release, Stop, or a connection loss prevent the app from starting the cut. Plasma-wifi reports which step failed. A new Run with probing enabled requires a new map. If the network drops during a move, the controller may finish the single bounded move it already received.
- The map represents the stock before cutting. Material that shifts or warps during cutting can move away from the measured height.

## Machine settings

| Setting | What it controls |
| --- | --- |
| Probe trip offset (mm) | For a floating head, the distance Z moves down between the tip first touching the plate and the switch tripping. With positive Z pointing up, plasma-wifi adds this measured offset to the reported trip Z to recover the surface height. Calibrate using the actual torch and probe assembly. |
| Probe travel Z (mm, machine coordinates) | The absolute Z for XY moves during probing. Set it to clear the highest stock and fixtures anywhere along the probe route and to stay inside Z travel. This setting requires a known machine Z reference. |
| Probe lower limit Z (mm, machine coordinates) | The lowest allowed endpoint of a probe move. A move that reaches this limit without a valid contact aborts the cycle. |
| Probe feed (mm/min) | The rate of the downward move. Set it for the switch repeatability and the mechanical travel available after the switch trips. |
| Probe XY travel feed (mm/min) | The speed between samples at the configured travel height. |
| Maximum height change (mm) | A limit on the difference between neighbouring samples. Readings beyond this limit stop the cycle for operator review. Set it to suit the expected stock shape and sample spacing. |

The probe pin and its polarity belong in FluidNC's configuration. The probe cycle needs a known machine position, an active G54 without temporary coordinate or tool offsets, the torch off, and a released probe before motion starts. Use the controller's reported trigger position for compensation. The Z where the motor finishes stopping can differ from the trigger position. [FluidNC probe configuration](https://github.com/bdring/FluidNC/blob/main/FluidNC/docs/config_items.yaml)
