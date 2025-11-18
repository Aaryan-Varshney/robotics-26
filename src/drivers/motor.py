class MotorDriver:
    def __init__(self, bot):
        self.bot = bot
        self.motor_board = bot.motor_board
        self.left_motor = self.motor_board.motors[0]
        self.right_motor = self.motor_board.motors[1]
    
    def power(self, left, right=None):
        if not right:
            right = left
        self.left_motor.power = left
        self.right_motor.power = right
    
    def read_power(self):
        return f'left: {self.left_motor.power}, right: {self.right_motor.power}'