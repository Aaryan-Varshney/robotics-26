"""
- Distance sensing. Perform the folflowing steps:
    - Start with your robot centred on the wall marker about 2000 mm from the wall.
    - Move towards the wall until you are less than 100 mm from the wall, then move back to 2000 mm
    - During this, illuminate the LEDs based on the following conditions:
        - LED B in red when the robot is more than 1500 mm from the wall.
        - LED B in blue when the robot is between 200 mm and 1500 mm from the wall.
        - LED B in green when the robot is less than 200 mm from the wall.
"""

from sr.robot3 import *
from numpy import pi

robot = Robot()

markers = robot.camera.see()
marker = markers[0] if markers else None
MOTOR_BOARD_NAME = 'SR0TEA'

left_motor = robot.motor_boards[MOTOR_BOARD_NAME].motors[0]
right_motor = robot.motor_boards[MOTOR_BOARD_NAME].motors[1]

motor_constant = 0.25
acceptance = 0.075 # tiny power increase/decrease for fine tuning of direction
adjustment = 0.025 # the range about the centre of the camera frame to determine whether we are going straight enough

left_correction = 0
right_correction = 0

# forward movement
if not marker:
    left_motor.power = -motor_constant
    right_motor.power = -motor_constant
    robot.sleep(0.5)

while markers and marker.position.distance >= 100:
    if marker.position.distance > 1500:
        robot.kch.leds[LED_B].colour = Colour.GREEN
    elif 200 < marker.position.distance <= 1500:
        robot.kch.leds[LED_B].colour = Colour.BLUE
    else:
        robot.kch.leds[LED_B].colour = Colour.RED
    
    markers = robot.camera.see()
    if not markers:
        break
    marker = markers[0]

    if marker.position.horizontal_angle > acceptance:
        left_motor.power = motor_constant + adjustment
        right_motor.power = motor_constant - adjustment
    elif marker.position.horizontal_angle < -acceptance:
        left_motor.power = motor_constant - adjustment
        right_motor.power = motor_constant + adjustment
    else:
        left_motor.power = motor_constant
        right_motor.power = motor_constant

    left_motor.power += left_correction
    right_motor.power += right_correction    

left_motor.power = 0
right_motor.power = 0

robot.sleep(2)

# REVERSE
markers = robot.camera.see()

right_correction = -0.04

while not markers:
    left_motor.power = - (motor_constant - left_correction)
    right_motor.power = - (motor_constant - right_correction)
    
    markers = robot.camera.see()

marker = markers[0]

while markers and marker.position.distance <= 2000:
    if marker.position.distance <= 200:

        robot.kch.leds[LED_B].colour = Colour.GREEN

    elif marker.position.distance <= 1500:

        robot.kch.leds[LED_B].colour = Colour.BLUE

    else:

        robot.kch.leds[LED_B].colour = Colour.RED

    markers = robot.camera.see()
    if not markers:
        break
    marker = markers[0]

    if marker.position.horizontal_angle > acceptance:
        left_motor.power = -(motor_constant - adjustment)
        right_motor.power = -(motor_constant + adjustment)
    elif marker.position.horizontal_angle < -acceptance:
        left_motor.power = -(motor_constant + adjustment)
        right_motor.power = -(motor_constant - adjustment)
    else:
        left_motor.power = -motor_constant
        right_motor.power = -motor_constant

    # Potentially wrong due to adding to the wrong power
    # left_motor.power += left_correction
    # right_motor.power += right_correction

    # Potentially correct
    left_motor.power -= left_correction
    right_motor.power += right_correction

left_motor.power = 0
right_motor.power = 0