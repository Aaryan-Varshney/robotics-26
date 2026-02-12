from abc import ABC, abstractmethod
import numpy as np
from sr.robot3 import OUT_H0

from src.utils import *

from src.constants import *

class Process(ABC):
    """Abstract base class for robot processes."""
    
    @abstractmethod
    def __init__(self, bot, *args, **kwargs):
        """Initialise the process"""
        self.bot = bot
        
    @abstractmethod
    def tick(self):
        """Run the process. Called every tick."""
        raise NotImplementedError()
        
    @abstractmethod
    def done(self):
        """Check if process should be killed"""
        raise NotImplementedError()
    
    @abstractmethod
    def complete(self):
        """finish the process before killing it"""
        raise NotImplementedError()
    
class Move(Process):
    """Takes in the bot, and the marker_id to drive to, and whether we are picking it up (defaults to True)"""
    def __init__(self, bot, marker_id, separation = 100, picking=True): # TODO: Change seperation to constant value
        
        self.bot = bot
        self.marker_id = marker_id
        self.separation = separation
        self.picking = picking

        self.seen_once = False
        self.missing_iterations = 0

        self.target = self.bot.objects.get(self.marker_id, None)
        self.completed = False
        
    def tick(self):
        
        self.target = self.bot.objects.get(self.marker_id, None)

        if self.target:
            self.missing_iterations = 0
            self.seen_once = True

            motor_power = calculate_motor_power(angle=self.target.position.horizontal_angle, distance=self.target.position.distance-self.separation)
            print("MOTOR POWER VALUE:", *motor_power)
            self.bot.MotorDriver.power(*motor_power)
            
        else:
            self.missing_iterations += 1

    def done(self):

        print("IN MOVE DONE, VALUE HORIZONTAL ANGLE:", self.target.position.horizontal_angle, ". VALUE Distance:", self.target.position.distance)
        
        if self.missing_iterations == 0:

            # if abs(self.target.position.horizontal_angle) <= CAMERA.ACCEPTANCE_RANGE: # TODO : Is this criteria too harsh (in order to choose whether to factor in horizontal angle)
            #     dist = (self.bot.UltrasoundDriver.read(1) + self.target.position.distance) / 2 # TODO : Check units, everything should be in mm?

            # else:
            #     dist = self.target.position.distance

            dist = self.target.position.distance
                
            if dist <= self.separation:
                self.completed = True
                return True
            
        else:

            if (self.seen_once == False and self.missing_iterations >= 10) or (self.missing_iterations >= 20):
                return True
            
        return False
    
    def complete(self):
        self.bot.MotorDriver.power(0)
        print("COMPLETED:", self.completed)
        return self.completed
            
class Align(Process):
    
    def __init__(self, bot, marker_id):
        self.bot = bot
        self.marker_id = marker_id

        self.missing_iterations = 0
        self.seen_once = False
        self.completed = False

    def tick(self):
        
        self.target = self.bot.objects.get(self.marker_id, None)

        if self.target:
            self.missing_iterations = 0
            self.seen_once = True

            motor_power = calculate_motor_power(angle=self.target.position.horizontal_angle, distance=0)
            self.bot.MotorDriver.power(*motor_power)
            
        else:
            self.missing_iterations += 1

    def done(self):

        if self.missing_iterations == 0:

            if abs(self.target.position.horizontal_angle) <= CAMERA.ACCEPTANCE_RANGE: # TODO : Is this criteria too harsh (in order to choose whether to factor in horizontal angle)
                self.completed = True
                return True
            
        else:

            if (self.seen_once == False and self.missing_iterations >= 10) or (self.missing_iterations >= 20):
                return True
            
        return False

    def complete(self):

        self.bot.MotorDriver.power(0)
        return self.completed


class FindMarker(Process):
    def __init__(self, bot, marker_ids):
        self.bot = bot
        self.marker_ids = marker_ids
        self.complete_ret = None
        
        self.bot.MotorDriver.power(0.3, -0.3)
        
    def tick(self):
        pass
        
    def done(self):
        
        for marker_id in self.marker_ids:
            if marker_id in self.bot.objects:
                self.complete_ret = marker_id
                return True
            
        return False
    
    def complete(self):
        self.bot.MotorDriver.power(0)
        return self.complete_ret
            

class Pick(Process):
    pass

class Drop(Process):
    pass

class DumbMove(Process):
    def __init__(self, bot, time):
        self.bot = bot
        self.drive_time = time
        self.start_time = self.bot.bot.time()
        
        self.bot.MotorDriver.power(0.40)
        
    def tick(self):
        pass
    
    def done(self):
        print(self.bot.bot.time())
        if self.bot.bot.time() - self.start_time >= self.drive_time:
            return True
        else:
            return False
        # return bool((self.bot.bot.time() - self.start_time) <= self.drive_time)
    
    def complete(self):
        return None

class SimPickPlace(Process):
    def __init__(self, bot, pick=True):
        self.bot = bot
        self.pick = pick

        self.bot.bot.servo_board.servos[0].position = -1

        self.bot.power_board.outputs[OUT_H0].is_enabled = bool(self.pick)
            
        self.bot.bot.servo_board.servos[0].position = 1

    def tick(self):
        pass

    def done(self):
        return True
    
    def complete(self):
        return True

class MoveArm(Process):
    """
    Add an attribute to LeBotJames to store whether the arm is currently closed or open
    If the input to the position parameter is the same as the current state, return done straight away
    Else wait for the time taken for the movement to happen before returning done
    """
    def __init__(self, bot, position):
        """
        Position: 0 = closed, 1 = open
        """
        self.bot = bot
        self.postion = position
        self.start_time = self.bot.bot.time()
        
    def tick(self):
        """
        Need to call the function to move the servo/arm exactly once as required
        """
        pass
    
    def done(self):
        durations = [0.8, 1.2] #[closing, opening]
        if self.bot.arm_position == self.position:
            return True
        else:
            # call the function to move the arm
            self.bot.bot.sleep(durations[self.position])
            return True

class TestProcess(Process):
    
    def __init__(self, bot):
        self.bot = bot

    def tick(self):

        print("\nSTATUS >> IN TICK")

        print("ZONE:", self.bot.zone)
        print("START_TIME:", self.bot.start_time)
        print("CURRENT_PROCESS:", self.bot.current_process)

        print("OBJECTS:", self.bot.objects)
        print("POSITION:", self.bot.position)

        print("STUCK:", self.bot.stuck)
        print("PROCESS_GEN:", self.bot.process_gen)

        print("IS_SIMULATED:", self.bot.is_simulated)

    def done(self):

        print("\nSTATUS >> IN DONE")

        return True
    
    def complete(self):
        
        print("\nSTATUS >> IN COMPLETE")

        return "Complete Ret"