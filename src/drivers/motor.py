from sr.robot3 import *
from src.utils import *

from src.constants_real import *


class MotorDriver:
    """Controls motors of robot for movement"""

    def __init__(self, bot):

        self.bot = bot
        
        if bot.is_simulated:
            self.motor_board = bot.motor_board
        else:
            self.motor_board = bot.motor_boards["SR0TH1Q"]


    def power(self, left, right=None):

        # TODO : Looks at current power, and if the new power is too much of a jump / decrease, it will adjust the new power for a more gradual change

        if right is None:
            right = left

        self.motor_board.motors[0].power = left
        self.motor_board.motors[1].power = right
    
    def read_powers(self):
        return f'left: {self.motor_board.motors[0].power}, right: {self.motor_board.motors[1].power}'
