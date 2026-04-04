from abc import ABC, abstractmethod
import numpy as np
from sr.robot3 import OUT_H0

from src.utils import *

from src.constants import *
from src.RRT.RRT import *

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
    def __init__(self, bot, marker_id, separation = 100): # TODO: Change seperation to constant value
        
        self.bot = bot
        self.marker_id = marker_id
        self.separation = separation

        self.seen_once = False
        self.missing_iterations = 0

        self.target = self.bot.objects.get(self.marker_id, None)
        self.completed = False
        
    def tick(self):
        
        self.target = self.bot.objects.get(self.marker_id, None)

        if self.target:
            # print("CAN SEE TARGET")
            self.missing_iterations = 0
            self.seen_once = True

            self.motor_power = calculate_motor_power(angle=self.target.position.horizontal_angle, distance=self.target.position.distance - self.separation)
            self.bot.MotorDriver.power(*self.motor_power)

            self.bot.tried_to_move = True
            
        else:
            print("!!! CANNOT SEE TARGET !!!")
            self.missing_iterations += 1

            self.bot.tried_to_move = False

    def done(self):

        if self.target:
            pass
            # print("IN MOVE DONE, VALUE HORIZONTAL ANGLE:", self.target.position.horizontal_angle, ". VALUE Distance:", self.target.position.distance)
        # print("Missing iterations:", self.missing_iterations)
        
        if self.missing_iterations == 0:

            # if abs(self.target.position.horizontal_angle) <= CAMERA.ACCEPTANCE_RANGE: # TODO : Is this criteria too harsh (in order to choose whether to factor in horizontal angle)
            #     dist = (self.bot.UltrasoundDriver.read(1) + self.target.position.distance) / 2 # TODO : Check units, everything should be in mm?

            # else:
            #     dist = self.target.position.distance

            dist = self.target.position.distance
                
            if dist <= self.separation or (self.motor_power[0] <= 0.1 and self.motor_power[1] <= 0.1):
                self.completed = True
                return True
        
        else:

            if (self.seen_once == False and self.missing_iterations >= 1) or (self.missing_iterations >= 2):
                return True
            
        return False
    
    def complete(self):
        self.bot.MotorDriver.power(0)
        return self.completed
            
class Align(Process):
    
    def __init__(self, bot, marker_id):
        self.bot = bot
        self.marker_id = marker_id

    def tick(self):
        
        self.target = self.bot.objects.get(self.marker_id, None)
        
        if self.target:
            
            print(self.target.position.horizontal_angle)
            constant_power = 0.18
            if self.target.position.horizontal_angle > 0:
                angle_sign = 1
                motor_power = (constant_power, -constant_power)
            else:
                angle_sign = -1
                motor_power = (-constant_power, constant_power)
            
            self.bot.MotorDriver.power(*motor_power)
            
            while self.target and angle_sign*self.target.position.horizontal_angle > CAMERA.ACCEPTANCE_RANGE:
                self.bot.update_objects()
                # self.bot.update_position()
                self.target = self.bot.objects.get(self.marker_id, None)
                print(self.target.position.horizontal_angle)
                # print(self.target.orientation.yaw)
                    
            self.bot.MotorDriver.power(0)
            self.bot.tried_to_move = True
            
        else:
            print("COULDN'T SEE MARKER IN ALIGN IN THE GET GO - DOING NOTHING")
            self.bot.tried_to_move = False


    def done(self):
        return True

    def complete(self):
        self.bot.MotorDriver.power(0)
        if self.target:
            dist = self.target.position.distance
        else: dist = None
        return dist

class FindMarker(Process):
    def __init__(self, bot, marker_ids, align=True):
        self.bot = bot
        self.marker_ids = marker_ids
        self.complete_ret = None
        self.align = align
        self.num_ticks = 0

        self.direction_to_turn = -1 # defaults left
        if self.bot.position[0] is not None and self.bot.position[1] is not None:
            angle = calculate_angle_to_coord(target_coords=(0, 0), position_vector=self.bot.position)
            if not np.isnan(angle):
                self.direction_to_turn = 1 if angle > 0 else -1
        

    def tick(self):
        # find_marker_power = 0.18
        # self.bot.MotorDriver.power(find_marker_power * self.direction_to_turn, -find_marker_power * self.direction_to_turn)

        # # TODO: TUNE SLEEP TO TURN 
        # self.bot.bot.sleep(0.75)
        # #self.bot.bot.sleep(1) very good before
        # self.bot.MotorDriver.power(0)
        # self.bot.bot.sleep(1)
        
        sub_process = DumbMove(self.bot, theta=self.direction_to_turn * (0.4))
        sub_process.tick()
        sub_process.complete()
        self.num_ticks += 1
        self.bot.tried_to_move = True
        
    def done(self):
        
        self.bot.update_objects()
        print("IN FIND MARKER DONE, OBJECTS SEEN:", self.bot.objects)

        for marker_id in self.marker_ids:
            if marker_id in self.bot.objects:
                self.complete_ret = marker_id
                self.bot.MotorDriver.power(0)
                return True
            
        if self.num_ticks >= 10: # TODO: Check Threshold
            self.complete_ret = None
            self.bot.MotorDriver.power(0)
            return True
            
        return False
    
    def complete(self):
        
        if self.align:
            self.bot.bot.sleep(0.25)
            sub_process = Align(self.bot, marker_id=self.complete_ret)
            sub_process.tick()
            sub_process.complete()
        
        self.bot.MotorDriver.power(0)
        self.bot.bot.sleep(0.25)
        return self.complete_ret
    
class DumbMove(Process):
    def __init__(self, bot, theta=None, dist=None, time=None):
        """
        Can specify angle, distance and time to drive
        Theta in rad, dist in millimetres, time in seconds
        Positive theta means turn right, negative means turn left
        If more than 1 are specified, they are executed in the order of theta, dist, time
        """
        self.bot = bot
        self.dist = dist
        self.theta = theta
        self.time = time
        
    def tick(self):
        start_time = self.bot.bot.time()
        curr_time = start_time
        prev_time = start_time
        sleep_dt = 0.05
        
        if self.theta is not None:
            start_time = self.bot.bot.time()
            curr_time = start_time
            prev_time = start_time
            
            self.theta = (self.theta + np.pi) % (2*np.pi) - np.pi # wraps to (-pi, pi] if it isn't already
            multiplier = 1 if self.theta > 0 else -1 # 1 for turning right, -1 for turning left
            turn_time = calculate_turn_time(self.theta)
            if not turn_time:
                turn_time=0
            self.bot.MotorDriver.power(multiplier * MOTORS.MOTOR_CONSTANT, multiplier * -MOTORS.MOTOR_CONSTANT)
            
            # self.bot.bot.sleep(turn_time)
            
            while curr_time - start_time < turn_time:
                self.bot.bot.sleep(sleep_dt)
                dt = curr_time - prev_time
                self.bot.update_position(dt) # dt since last update
                prev_time = curr_time
                curr_time = self.bot.bot.time()

            self.bot.tried_to_move = True
            # print('TURNED FOR THETA:', self.theta, 'IN TIME:', curr_time - start_time, 'TIME CALCULATED:', turn_time)

        if self.dist is not None:
            start_time = self.bot.bot.time()
            curr_time = start_time
            prev_time = start_time
            
            multiplier = 1 if self.dist > 0 else -1 # determines forward or backwards
            drive_time = calculate_drive_time(abs(self.dist)) # power not build, could remove power built thing from the util functions
            if not drive_time:
                drive_time = 0
            self.bot.MotorDriver.power(multiplier * MOTORS.MOTOR_CONSTANT)
            # self.bot.bot.sleep(drive_time)

            while curr_time - start_time < drive_time:
                self.bot.bot.sleep(sleep_dt)
                dt = curr_time - prev_time
                self.bot.update_position(dt) # dt since last update
                prev_time = curr_time
                curr_time = self.bot.bot.time()

            self.bot.tried_to_move = True
            # print('DROVE FOR DIST:', self.dist, 'IN TIME:', curr_time - start_time, 'TIME CALCULATED:', drive_time)

        if self.time is not None:
            start_time = self.bot.bot.time()
            curr_time = start_time
            prev_time = start_time
            
            time = abs(time)
            self.bot.MotorDriver.power(MOTORS.MOTOR_CONSTANT)
            # self.bot.bot.sleep(time)
            
            while curr_time - start_time < time:
                self.bot.bot.sleep(sleep_dt)
                self.bot.update_position(curr_time - prev_time) # dt since last update
                prev_time = curr_time
                curr_time = self.bot.bot.time()

            self.bot.tried_to_move = True

            
    def done(self):
        return True
    
    def complete(self):
        self.bot.MotorDriver.power(0)
        self.bot.bot.sleep(0.25)
        return None
    
class SmartMove(Process):
    def __init__(self, bot, target_coordinates):
        self.bot = bot
        self.grid = initialise_RRT_grid(RRT_cell_size = RRT.CELL_SIZE)

        self.target_coordinates = target_coordinates
        self.current_coordinates = self.bot.position
        self.step_length = RRT.STEP_SIZE

        self.next_checkpoint = None
        self.last_coordinates = None

    def tick(self):
        
        RRTClass = RRTStar(self.current_coordinates, self.target_coordinates, self.grid,
                     self.step_length, RRT.MAX_ITERATIONS, RRT.ACCEPTANCE_RANGE, RRT.SEARCH_RADIUS, RRT.GOAL_SAMPLE_RATE, RRT.CELL_SIZE)
        self.wasSuccessful = RRTClass.plan()
        if self.wasSuccessful:
            self.path = RRTClass.path
            print("PATH: ", self.path)
            print()
        else:
            print("NO PATH FOUND")
            return
        
        for self.next_checkpoint in self.path[1:]:

            # turn to face checkpoint
            angle = calculate_angle_to_coord(self.next_checkpoint, self.current_coordinates)# * 0.92

            turn_process = DumbMove(self.bot, theta=angle)
            turn_process.tick()
            turn_process.complete()

            self.bot.update_position(0)
            if self.bot.position is None or not(all(self.bot.position)):
                theta = np.atan2(self.next_checkpoint[1] - self.current_coordinates[1],
                                                       self.next_checkpoint[0] - self.current_coordinates[0])
                self.current_coordinates = (*self.current_coordinates[:-1], theta)
            else: self.current_coordinates = self.bot.position
            
            # continuously adjust to position
            position_log = [self.current_coordinates]
            while True:

                dist = distance(self.next_checkpoint, self.current_coordinates) * 1000 # mm
                angle = calculate_angle_to_coord(self.next_checkpoint, self.current_coordinates)
        
                motor_power = calculate_motor_power(angle, dist)
                self.bot.MotorDriver.power(*motor_power)

                self.bot.bot.sleep(0.5)

                self.bot.update_position(0)
                if self.bot.position is None or not(all(self.bot.position)):

                    if len(position_log) == 1:
                        estimated_dist = 0.15
                        x_new = self.current_coordinates[0] + estimated_dist * np.cos(self.current_coordinates[2])
                        y_new = self.current_coordinates[1] + estimated_dist * np.sin(self.current_coordinates[2])

                        self.current_coordinates = (x_new, y_new, self.current_coordinates[2])

                    else:
                        delta_x = position_log[-1][0] - position_log[-2][0]
                        delta_y = position_log[-1][1] - position_log[-2][1]
                        delta_t = position_log[-1][2] - position_log[-2][2]

                        x_new = self.current_coordinates[0] + delta_x
                        y_new = self.current_coordinates[1] + delta_y
                        t_new = self.current_coordinates[2] + delta_t

                        self.current_coordinates = (x_new, y_new, t_new)

                else: self.current_coordinates = self.bot.position
                position_log.append(self.current_coordinates)

                if distance(self.current_coordinates, self.next_checkpoint) <= RRT.ACCEPTANCE_RANGE:
                    self.bot.MotorDriver.power(0)
                    break

    def done(self):
        return True
    
    def complete(self):
        self.bot.MotorDriver.power(0)
        return self.wasSuccessful

class MoveArm(Process):
    """
    Takes in the bot, the arm to move ('top' or 'bottom'), and the new state to move to (0 or 1) where 0 is the initial state and 1 is the alternate state
    """
    def __init__(self, bot, arm, new_state):
        self.bot = bot
        self.arm = arm
        self.new_state = new_state
    
    def tick(self):
        if self.arm == 'bottom':
            if self.new_state == 1:
                self.bot.ArmDriver.BottomArm.alternate()
            if self.new_state == 0:
                self.bot.ArmDriver.BottomArm.initial()
        elif self.arm == 'top':
            if self.new_state == 1:
                self.bot.ArmDriver.TopArm.alternate()
            if self.new_state == 0:
                self.bot.ArmDriver.TopArm.initial()

        self.bot.tried_to_move = False      
    
    def done(self):
        return True
    
    def complete(self):
        self.bot.bot.sleep(0.5)
        return None

class SimPickPlace(Process):
    def __init__(self, bot, pick=True):
        self.bot = bot
        self.pick = pick

        self.bot.bot.servo_board.servos[0].position = -1
        self.bot.bot.sleep(1)
        self.bot.bot.power_board.outputs[OUT_H0].is_enabled = self.pick
        self.bot.bot.sleep(1)    
        self.bot.bot.servo_board.servos[0].position = 1

    def tick(self):
        self.bot.tried_to_move = False
        pass

    def done(self):
        return True
    
    def complete(self):
        return True

class MoveUltrasound(Process):
    def __init__(self, bot, sep=MOTORS.ULTRASOUND_STOPPING_DISTANCE):
        """
        Takes in the bot and the separation from the front of the ultrasound to stop at
        """
        # TODO define a constant for the stopping distance to pick a sample
        self.bot = bot
        self.stopping_dist = sep
        self.log = []
        self.complete_ret = False # TODO See if this is required
        self.start_time = self.bot.bot.time()
        self.curr_time = self.start_time
        self.prev_time = self.start_time
        
    def tick(self):
        self.curr_time = self.bot.bot.time()
        dt = self.curr_time - self.prev_time
        print("DT:", dt)
        self.bot.MotorDriver.power(MOTORS.ULTRASOUND_MOTOR_CONSTANT)
        self.bot.update_position(dt)
        self.prev_time = self.curr_time
        self.bot.tried_to_move = True
    
    def done(self):
        dist = self.bot.UltrasoundDriver.read()
        print("DISTANCE:", dist)
        self.log.append(dist)
        
        if dist <= self.stopping_dist and dist != 0:
            return True
        # add other criteria for returning True such as no change in distance for several iterations
        return False
    
    def complete(self):
        print('MOVE ULTRASOUND TOOK TIME', self.curr_time - self.start_time)
        self.bot.MotorDriver.power(0)
        self.bot.bot.sleep(0.25)
        return None

class FindMoveGen(Process):
    def __init__(self, bot, marker_id):
        self.bot = bot
        self.marker_id = marker_id
        self.complete_ret = None

        self.start_time = self.bot.bot.time()
        self.current_time = self.start_time
        self.previous_time = self.start_time

        self.process_gen = self.process_generator()  # <- Keep a persistent generator
        self.current_process = None
        self.is_complete = False

    def process_generator(self):
        print('GENERATOR STARTED - finding')
        yield FindMarker(self.bot, self.marker_id)
        print('FindMarker finished')
        print('Starting Move')
        yield Move(self.bot, self.marker_id, separation=500)
        print('Move finished')
        yield Align(self.bot, self.marker_id)
        print('Align finished')
        print('Starting Move Ultrasound')
        yield MoveUltrasound(self.bot)
        print('Move Ultrasound finished')

    def tick(self):
        self.current_time = self.bot.bot.time()
        self.delta_time = self.current_time - self.previous_time

        self.bot.update_position(self.delta_time) # Updates position since the last tick
        # Check if we have to do this here because we only tick on the outside once while in this process
        
        if not self.current_process:
            try:
                self.current_process = next(self.process_gen)
                self.is_complete = False
            except StopIteration:
                print("STATUS >> all processes in PickPalletGen process generator complete")
                self.is_complete = True
                return
            
        self.current_process.tick()
        if self.current_process.done():
            self.current_process.complete()
            self.current_process = None
        
        self.previous_time = self.current_time
    
    def done(self):
        return self.is_complete

    def complete(self):
        self.bot.motors.power(0)

class KnockSample(Process):
    def __init__(self, bot, marker_id, direction=None):
        """
        Takes in the bot, the marker_id to knock down, and the direction to turn if known
        If direction is not known, it will default to turning in the direction of the angle to the marker if the position is known
        Tries to turn sufficiently to knock the sample off the platform
        """
        self.bot = bot
        self.complete_ret = None
        self.marker_id = marker_id
        self.direction = direction
        
    def tick(self):
        markers = self.bot.obects
        if self.direction is None:
            pass
        pass
    
    def done(self):
        pass
    
    def complete(self):
        pass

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
        self.bot.tried_to_move = False

    def done(self):

        print("\nSTATUS >> IN DONE")

        return True
    
    def complete(self):
        
        print("\nSTATUS >> IN COMPLETE")

        return "Complete Ret"