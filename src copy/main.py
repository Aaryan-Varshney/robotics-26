from sr.robot3 import *
import numpy as np

from src import process
from src import utils
from src import constants

class LeBotJames:
    """The Superclass of our Robot"""

    def __init__(self, existing = None):

        if existing is None:
            self.bot = Robot()
        else:
            self.bot = existing

        self.MotorDriver = None
        self.ServoDriver = None
        self.UltrasoundDriver = None

        self.zone = self.bot.zone
        self.start_time = self.bot.time()
        self.previous_time = self.bot.time()
        self.current_time = self.bot.time()
        self.delta_time = 0

        self.objects = {}
        self.position = None

        self.cubes_in_labotory = []
        self.cube_in_suction = False

        self.stuck = False
        self.complete_ret = None
        self.is_complete = False

        self.process_gen = self.process_generator()
        self.current_process = None

        self.is_simulated = bool(str(self.bot.mode) == "RobotMode.DEV")

        #TODO: Track Historic Objects?

    def process_generator(self):
        """Generates the processes to run"""
        #TODO: Complete Function (perhaps have different stragies that we can choose from?)
        yield process.DumbMove(self, time=10)
        
        # yield process.Move(self, marker_id=141, separation=100)
        # self.bot.sleep(2)
        # yield process.DumbMove(self, time=1)
        # self.bot.sleep(2)
        # yield process.FindMarker(self, marker_ids=[18,19])
        # self.bot.sleep(2)
        # yield process.Move(self, marker_id=self.complete_ret, separation=500)

    def update_objects(self):
        """Update objects the robot can see"""

        markers = self.bot.camera.see()

        self.objects = {}
        for marker in markers:
            self.objects[marker.id] = marker

        self.position = utils.pose_estimation(markers) #TODO: Update to average Triangulation, Pose Estimation, & Kalman filter

    def is_stuck(self):
        """Check is the robot is stuck"""
        #TODO: Complete Function
        return False
    
    def tick(self):
        """Called every tick"""

        self.update_objects()
        self.stuck = self.is_stuck()

        if self.stuck:
            #TODO: Perform actions to unstick robot
            pass
        
        self.current_time = self.bot.time()
        self.delta_time = self.current_time - self.previous_time

        if not self.current_process:
            try:
                self.current_process = next(self.process_gen)
                self.is_complete = False
            except StopIteration:
                print("All Processes Complete")
                quit()

        self.current_process.tick()

        if self.current_process.done():
            self.complete_ret = self.current_process.complete()
            self.current_process = None
        
        self.previous_time = self.current_time