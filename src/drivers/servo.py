from sr.robot3 import OUT_H0, SERVO, INPUT, OUTPUT

# class ServoDriver:
#         def __init__(self, bot):
#             self.bot = bot
#             self.bot.power_board.outputs[OUT_H0].is_enabled = False
#             self.bot.servo_board.servos[0].position = 0
#             self.bot.servo_board.servos[0].position = -1
#             self.suction_arm_centre_height = 555 # mm
#             self.suction_arm_unit_constant = 400 # mm per unit position

#         def set_arm_height(self, height):
#             """Takes in the height of the bottom of the suction cup in mm"""
#             position = (height - self.suction_arm_centre_height) / self.suction_arm_unit_constant
#             if abs(position) > 1:
#                 position = 1 if position > 0 else -1
#             print("Position", position)
#             print("Suction arm position", position)
#             self.bot.servo_board.servos[0].position = position

#         def set_suction(self, suction:bool):
#             """Takes in boolean to turn on or off the suction"""
#             self.bot.power_board.outputs[OUT_H0].is_enabled = suction


"""
Hopefully this is all that we need to call from our python code, and the arduino will handle the rest with its functions
robot.arduino.command("O")  # open
robot.arduino.command("C")  # close
INSHALLAH THESE WORK ONG
"""

class ServoDriver:
    def __init__(self, bot):
        self.bot = bot
        self.arduino = bot.arduino
        # Add the serial code of the arduino board if required to attribute above
        self.arduino.pins[2].mode=INPUT
        
    def close_arm(self):
        self.arduino.command('C')
    def open_arm(self):
        self.arduino.command('O')   