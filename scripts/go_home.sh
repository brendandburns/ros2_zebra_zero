#!/bin/bash

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
python3 "${SCRIPT_DIR}/switch_controller.py" zebra_zero || exit $?

ros2 topic pub /zebra_zero/commands std_msgs/msg/Float64MultiArray "data:
- 0
- 1.57
- -1.57
- 0
- -1.57
- 0
" -1