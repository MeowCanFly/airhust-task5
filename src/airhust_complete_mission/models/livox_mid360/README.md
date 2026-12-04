# Livox MID-360 model override

This model comes from the PX4 SITL model at
`Tools/simulation/gazebo/sitl_gazebo/models/livox_mid360`. The repository copy
adds `<always_on>true</always_on>` to the `laser_livox` sensor so a clean
headless launch publishes `/livox/lidar`.

`mission.launch` places this package's `models` directory first in
`GAZEBO_MODEL_PATH`, so Gazebo loads this override. The Livox Gazebo plugin
uses the absolute `mid360.csv` path in its SDF configuration. The standard VM
already provides that file at the documented `$HOME/PX4-Autopilot` location.
The repository therefore does not duplicate the 16 MB scan pattern.
