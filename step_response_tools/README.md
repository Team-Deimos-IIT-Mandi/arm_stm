# Step Response Tools for ADRC Tuning
#
# This folder is self-contained — does NOT modify the main firmware.
#
# Workflow:
#   1. Connect arm via USB
#   2. Collect step response:
#        python step_response_logger.py --port /dev/ttyACM0 --joint pitch --pwm 150
#   3. Fit plant model & get ADRC params:
#        python fit_and_tune.py step_response_pitch.csv
#   4. Copy the printed b0/wo/wc values into RobotConfig.h
#
# Files:
#   step_response_logger.py  — Sends open-loop PWM steps, logs raw encoder response
#   fit_and_tune.py          — Fits 1st-order model, computes ADRC b0/wo/wc
