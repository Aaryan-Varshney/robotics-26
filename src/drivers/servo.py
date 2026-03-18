# class ServoDriver:
#     def __init__(self, bot):
#         """
#         Initialises the ServoDriver. The state 0 means the arm is down, and state 1 means the arm is up.
#         Need to fiddle with the power and time values to find the correct combinations - currently guesses.
#         """
#         self.bot = bot
#         self.arm_motor_board = bot.motor_boards['SR0KG17'] # TODO fill in the correct motor board name
#         self.arm_motor = self.arm_motor_board[0]
#         self.state = 0
    
#     def open(self):
#         if self.state != 1:    
#             arm_open_speed = 0.4
#             arm_open_time = 0.3
#             self.arm_motor.power = arm_open_speed
#             self.bot.bot.sleep(arm_open_time)
#             self.state = 1
        
#     def close(self):
#         if self.state != 0:
#             arm_close_speed = -0.4
#             arm_close_time = 0.3
#             self.arm_motor.power = arm_close_speed
#             self.bot.bot.sleep(arm_close_time)
#             self.state = 0


from sr.robot3 import *

# Motor 1 = bottom arm
# Positive Power = Moves Upwards

print("This is a test")

bot = Robot()
motor1 = bot.motor_boards['SR0KG17'].motors[1]


motor1.power = 0.2* (2**0.5)
bot.sleep(0.9) # 90 degrees
motor1.power = 0

bot.sleep(5)

motor1.power = -0.1
bot.sleep(0.6) # 90 degrees
motor1.power = 0
