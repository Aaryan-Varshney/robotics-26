class ServoDriver:
    def __init__(self, bot, params_dict):
        """
        Initialises each servo driver. The state 0 is the initial position, and state 1 is the other position.
        """
        self.bot = bot
        self.arm_motor_board = bot.motor_boards['SR0KG17'] # TODO fill in the correct motor board name
        self.params_dict = params_dict
        
        self.arm_motor = self.arm_motor_board.motors[self.params_dict['motor_numbers']]
        self.open_time = self.params_dict['open_time']
        self.open_speed = self.params_dict['open_speed']
        self.close_time = self.params_dict['close_time']
        self.close_speed = self.params_dict['close_speed'] 
        self.state = self.params_dict['state']
    
    def open(self):
        if self.state != 1:    
            self.arm_motor.power = self.open_speed
            self.bot.sleep(self.open_time)
            self.state = 1
            self.arm_motor.power = 0
        
    def close(self):
        if self.state != 0:
            self.arm_motor.power = self.close_speed
            self.bot.sleep(self.close_time)
            self.state = 0
            self.arm_motor.power = 0
     
class ArmDriver:
    def __init__(self, bot):
        """
        Hello
        """
        self.bot = bot
        self.arm_motor_board = bot.motor_boards['SR0KG17'] # TODO fill in the correct motor board name
        self.BottomArm = ServoDriver(bot, {
            'motor_numbers': 1,
            'open_time': 0.65,
            'open_speed': 0.2,
            'close_time': 0.6,
            'close_speed': -0.1,
            'state': 0
        })
        self.TopArm = ServoDriver(bot, {
            'motor_numbers': 0,
            'open_time': 0.5,
            'open_speed': -0.35,
            'close_time': 0.5,
            'close_speed': 0.35,
            'state': 0
        })
