#!/bin/bash
# Deactivates the UR hardware component. Its name is the ur_type of the description.
# Usage: ./deactivate_hardware.sh <ur_type>, e.g. ./deactivate_hardware.sh ur7e
UR_TYPE=${1:?Usage: ./deactivate_hardware.sh <ur_type>, e.g. ur7e}

ros2 control set_hardware_component_state -c /b_controlled_box_cm "$UR_TYPE" inactive
