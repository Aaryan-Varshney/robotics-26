from numpy import sign

from sr.robot3 import *
from src.utils import *

from src.constants import *


class MotorDriver:
    """Controls motors of robot for movement"""

    def __init__(self, bot):

        self.bot = bot
        
        if bot.is_simulated:
            self.motor_board = bot.motor_board
            self.left_sign = -1 # Wiring is reversed
            self.right_sign = 1
        else:
            self.motor_board = bot.motor_boards[MOTORS.MOTOR_BOARD_NAME]
            self.left_sign = 1
            self.right_sign = 1

    def power(self, left, right=None):

        if right is None:
            right = left

        # (Better?) Alternative to Build Motor Power - Right now have it such that if the change in power is too drastic, then it will adjust the new power for a more gradual change
        #      - UNLESS new power is 0, in which case it will immediately stop the motor.
        if (left != 0) and (abs(left - self.motor_board.motors[0].power) > MOTORS.MAX_POWER_CHANGE):
            left = self.motor_board.motors[0].power + sign(left - self.motor_board.motors[0].power)*MOTORS.MAX_POWER_CHANGE
        if (right != 0) and (abs(right - self.motor_board.motos[1].power) > MOTORS.MAX_POWER_CHANGE):
            right = self.motor_board.motors[1].power + sign(right - self.motor_board.motors[1].power)*MOTORS.MAX_POWER_CHANGE

        self.motor_board.motors[0].power = self.left_sign * left
        self.motor_board.motors[1].power = self.right_sign * right
    
    def read_powers(self):
        return f'left: {self.motor_board.motors[0].power}, right: {self.motor_board.motors[1].power}'
