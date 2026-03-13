from sr.robot3 import OUTPUT, INPUT
from numpy import median

class UltrasoundDriver:
        def __init__(self, bot):
            self.bot = bot
            self.arduino = bot.arduino
        
            # TODO: Change to 2026 Pin Values
            self.front_pins = (9, 10)
            # self.left_pins = (4, 5)
            # self.right_pins = (6, 7)
            # self.back_pins = (8, 9)

            # self.pins_list = [self.front_pins, self.left_pins, self.right_pins, self.back_pins]
            self.pins_list = [self.front_pins]
            
            for couple in self.pins_list:
                self.arduino.pins[couple[0]].mode = OUTPUT
                self.arduino.pins[couple[1]].mode = INPUT
                # Initialises the pins to be input and output

        def read(self, sensor_num=1): # front by default
            """
            Reads the distance from a specified sensor (1-4)
            1 - front, 2 - left, 3 - right, 4 - back
            """
            pins = self.pins_list[sensor_num - 1]
            reading = median([self.arduino.ultrasound_measure(*pins) for _ in range(3)])
            return reading
            # Returns the median of 3 readings to reduce noise