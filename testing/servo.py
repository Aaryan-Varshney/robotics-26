from sr.robot3 import *

bot = Robot()
MOTOR_BOARD_NAME = "SR0TEA"

# # Left Motor, 0
# print("TURNING LEFT MOTOR (FORWARDS)")
# bot.motor_board.motors[0].power = 0.5
# bot.sleep(5)
# bot.motor_board.motors[0].power = 0


# # Right Motor, 1
# print("TURNING RIGHT MOTOR (FORWARDS)")
# bot.motor_board.motors[1].power = 0.5
# bot.sleep(5)
# bot.motor_board.motors[1].power = 0


# # Test Camera
# bot.sleep(2)
# print(bot.camera.see())
# bot.camera.capture(save = 'Photo.png')

# bot.power_board.outputs[OUT_H0].is_enabled = False
# bot.servo_board.servos[2].position = 0
# bot.servo_board.servos[2].position = 1

# board = bot.servo_board
# bot.arduino.command("y")

# bot.power_board.outputs[OUT_H1].is_enabled = False

# bot.arduino.command("x")

import RPi.GPIO as GPIO
import time

# GPIO pins
SERVO_PIN = 2
BUTTON_PIN = 17

GPIO.setmode(GPIO.BCM)
GPIO.setup(SERVO_PIN, GPIO.OUT)
GPIO.setup(BUTTON_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

# Set up PWM for servo (50Hz is standard)
servo = GPIO.PWM(SERVO_PIN, 50)
servo.start(0)

def set_angle(angle):
    duty = 2 + (angle / 18)
    servo.ChangeDutyCycle(duty)
    time.sleep(0.5)
    servo.ChangeDutyCycle(0)

try:
    print("Waiting for button press...")
    while True:
        if GPIO.input(BUTTON_PIN) == GPIO.LOW:  # button pressed
            print("Button pressed! Moving servo to 90°")
            set_angle(90)
            time.sleep(1)  # prevent multiple triggers

except KeyboardInterrupt:
    pass
    
finally:
    servo.stop()
    GPIO.cleanup()