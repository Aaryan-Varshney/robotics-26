from sr.robot3 import *
import time

# here is our code

robot = Robot()
left_motor = robot.motor_board.motors[0]
right_motor = robot.motor_board.motors[1]

left_motor_correction = 0
right_motor_correction = 0

left_90_time = 0.65

def stop_robot(pause_time = 1):
    left_motor.power = 0
    right_motor.power = 0
    robot.sleep(pause_time)


def drive_straight(time, initial_power = 0.5):
    if initial_power > 0:
        left_motor.power = max((initial_power + left_motor_correction), 0)
        right_motor.power = max((initial_power + right_motor_correction), 0)
    else:
        left_motor.power = min((initial_power - left_motor_correction), 0)
        right_motor.power = min((initial_power - right_motor_correction), 0)
    robot.sleep(time)
    stop_robot()


def turn_left(time,power = 0.5):
    left_motor.power = -power + left_motor_correction
    right_motor.power = power + right_motor_correction
    robot.sleep(time)
    stop_robot()

# Change all these times completely as required

drive_straight(3.60)
turn_left(0.695)

drive_straight(3.15)
turn_left(1.10)

drive_straight(4.60)
turn_left(1.20)

drive_straight(2.95)
turn_left(0.685)

drive_straight(3.00)
turn_left(1.15)

drive_straight(4.60)
turn_left(1.10)

drive_straight(3.05)
turn_left(0.685)

drive_straight(3.15)
turn_left(1.10)

drive_straight(4.60)