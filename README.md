# ORTHOALIGN AI

Bone-realignment demonstrator (GENAIOT, Physical AI) - ROS 2 Jazzy workspace.
Two cameras -> perception -> correction plan -> digital-twin check -> operator validation -> hexapod (ESP32).

## Layout
- `src/orthoalign_interfaces` : messages, services, action
- `src/orthoalign_core`       : nodes (camera, perception, alignment, panel, esp32 bridge), launch, params
- `esp32_firmware/hexapod`    : ESP32 hexapod + crank-slider servo (Arduino, ESP32Servo)
- `esp32_firmware/panel`      : ESP32 buttons + LEDs (Arduino)

## Build and run
    colcon build --symlink-install && source install/setup.bash
    ros2 launch orthoalign_core ortho.launch.py mode:=real     # or mode:=sim

With `mock: true` (default in params.yaml) the chain runs without hardware.
Empty files wait for other decisions: `sim_bridge_node.py`, `gateway.py`; `vision.py` is a stub.

## Assembly-day checks
    ros2 service call /hexapod/enable std_srvs/srv/Trigger
    ros2 topic pub --once /hexapod/servo_raw std_msgs/msg/Float32MultiArray "{data: [6, 90]}"
