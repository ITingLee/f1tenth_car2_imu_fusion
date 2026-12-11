# Smoother offline centerline

`src/f1tenth_control/scripts/extract_centerline.py` now tests stronger periodic
Gaussian smoothing, chooses the route with the lowest peak estimated steering,
and accepts a candidate only after the entire polyline passes the requested
center-point clearance check. Spare corridor width can be used to round bends;
the old smoothing pass insisted on almost the full original skeleton clearance.

Run the same extraction command as before. New options have defaults:

```bash
python3 src/f1tenth_control/scripts/extract_centerline.py /path/to/track.yaml \
  --output-dir /path/to/centerline_smooth \
  --smooth-distance 0.45 --wheelbase 0.33 --max-steer 0.26
```

Use a new output directory to compare the new preview against the old route.
The actual map YAML and its referenced image are required; a screenshot cannot
replace the occupancy map. The old CSV is not changed by updating the program:
regenerate the CSV and explicitly select that new file in the controller.

The CSV still contains three numeric columns, `x_m,y_m,yaw_deg`, with no header
or speed column and a repeated first row at the end. Obstacle/unknown cells
are retained by default. The existing explicit speckle-removal option is unchanged.

`--smooth-distance` is the maximum smoothing scale in meters. The program tries
several scales and blends, retaining the original route if none improves peak
steering while meeting the clearance requirement. Set it to zero to recover
the old geometry. It is not a steering command or a promised turning radius.

The default wheelbase matches the current MPPI model (0.33 m). The 0.26-rad
symmetric steering check fits within the supplied servo calibration:
`servo = -1.2135 * angle + 0.5304`, allowed servo range `[0.15, 0.85]`.
Those configured endpoints correspond to approximately `[-0.26337, 0.31347]` rad.
Use the measured wheelbase/calibration if the actual vehicle differs.

Report fields:

- `max_estimated_steering_before_rad`: before the additional smoothing.
- `max_estimated_steering_deg`: largest three-point curvature estimate afterward.
- `estimated_steering_check_passed`: whether that estimate meets `--max-steer`.
- `clearance_check_passed`: existing full-polyline center-clearance check.
- `smoothing_sigma_m`: selected scale; zero means no new smoothing was accepted.

Orange preview points flag estimates exceeding the steering limit. A clearance
pass alone does not establish steering feasibility. Discrete curvature is only
an estimate: full vehicle footprint, continuous curve curvature, localization
and closed-loop tracking errors still need validation. This update does not
change MPPI's steering limits; the current `hardware_mppi.py` has
`self.delta_lim = 0.52`, so smoothing cannot guarantee that output commands
will stay within the driver's allowed range.

Validation against repository commit `c766a65`: five geometry tests passed;
the existing Car 1 example produced a closed, headerless three-column CSV with
correct yaw/direction and no removed obstacles. Peak estimated steering fell
from 73.65 to 53.07 degrees, with clearance lower bound 0.232 m against 0.225 m
required. This example still fails the 0.26-rad steering check; do not treat it
as a drive-ready route. No hardware testing or recalculation of the new map
shown in the chat screenshot was performed.

Tests (requires pytest and the generator's existing Python dependencies):

```bash
python3 -m pytest src/f1tenth_control/test/test_centerline_smoothing.py -q
```
