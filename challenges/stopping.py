"""
This challenge is designed to test the robot’s ability to move precisely.

While it is possible to slowly move from one place to another adjusting as you go, it is very beneficial for a robot to be able to move both accurately and quickly.

To complete this challenge, place your robot 3m away from an arena wall marker. Your robot must drive towards the wall marker and stop within 100mm of it without touching it, and it must do so within 5 seconds of starting to move.
"""

from sr.robot3 import *
import time

robot = Robot()

MOTOR_BOARD_NAME  = 'SR0TEA'
motor_constant = 0.75
left_motor = robot.motor_boards[MOTOR_BOARD_NAME].motors[0]
right_motor = robot.motor_boards[MOTOR_BOARD_NAME].motors[1]

markers = robot.camera.see()
marker = markers[0] if markers else None

if not marker:
    left_motor.power = -0.5
    right_motor.power = -0.5
    robot.sleep(0.5)

left_correction = 0
right_correction = 0

duration = 5
start_time = time.time()

stopping_distance = 175 # mm Stop further away to allow for rolling at the end

while markers and marker.position.distance >= stopping_distance:
    markers = robot.camera.see()
    marker = markers[0] if markers else None
    if not marker:
        break
    left_motor.power = motor_constant + left_correction
    right_motor.power = motor_constant + right_correction

left_motor.power = 0
right_motor.power = 0
end_time = time.time()

print(f'Time taken to move from 3m to {stopping_distance}mm: {end_time - start_time} seconds')