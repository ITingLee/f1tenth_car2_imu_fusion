# Car 1 waypoint example for MPPI

`track.yaml` and `track.pgm` are the matching occupancy map. `centerline_waypoints.csv` uses **three numeric columns without a header**:

| Column | Meaning | Unit |
| --- | --- | --- |
| 1 | x in the map frame | m |
| 2 | y in the map frame | m |
| 3 | tangent yaw in the map frame | degrees |

There is no target-speed column. The MPPI controller must set its own speed and convert yaw to radians if needed. The last row repeats the first row to close the loop; loaders that wrap indices may drop that final duplicate. The first row is selected near the map origin, not an identified physical starting line. Direction is counterclockwise.

The example contains 252 distinct waypoints and one repeated endpoint. The report found a minimum center-point clearance lower bound of approximately 0.245 m, against the requested 0.225 m. This is not full vehicle-footprint, steering-radius or localization validation. No single-pixel obstacles were removed from this example.

For driving, the estimated vehicle pose and CSV must share the same map frame. Wheel/IMU odometry alone does not establish pose in a saved map after a restart. Use a working map localization method (AMCL or another validated method) before MPPI tracking. Loading a CSV does not start the controller.
