#!/bin/bash

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
python3 "${SCRIPT_DIR}/switch_controller.py" velocity_controller || exit $?

ros2 topic pub /velocity_controller/commands std_msgs/msg/Float64MultiArray "data:
- 0.1
- 0
- 0
- 0
- 0
- 0
" -1
