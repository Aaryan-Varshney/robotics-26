from sr.robot3 import *
import numpy as np

from src import process
from src import utils
from src import constants
from src.filter.localiser import UKFLocaliser, localisation_tick
from src.filter.kf_utils import count_wall_markers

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
        
        # Kalman filter stuff
        self.localiser = UKFLocaliser() # Initialises the UKF localiser with default parameters
        # self.last_uL = 0.0 # Latest left motor power
        # self.last_uR = 0.0 # Latest right motor power

        self.objects = {}
        self.position = None # TODO Determine where we want to start and initialise accordingly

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

        # yield process.FindMarker(self, marker_ids=[141])
        # self.bot.sleep(0.5)
        # yield process.Align(self, marker_id=141)
        # self.bot.sleep(0.5)
        # yield process.Move(self, marker_id=141, separation=1300)
        # self.bot.sleep(0.5)
        # yield process.Align(self, marker_id=141)
        # self.bot.sleep(0.5)
        # yield process.DumbMove(self, dist=1400)
        # self.bot.sleep(0.5)
        # yield process.FindMarker(self, marker_ids=[9])
        # self.bot.sleep(0.5)
        # yield process.Align(self, marker_id=9)
        # self.bot.sleep(0.5)
        # yield process.Move(self, marker_id=9, separation=1300)
        # self.bot.sleep(0.5)
        # yield process.Align(self, marker_id=9)
        # self.bot.sleep(0.5)
        # yield process.DumbMove(self, dist=1000)

        while True:
            yield process.TestProcess(self)
        
        pass

    def update_objects(self):
        """Update objects the robot can see"""

        markers = self.bot.camera.see()

        self.objects = {}
        for marker in markers:
            self.objects[marker.id] = marker

        # # Measurements for the UKF:
        # wall_pose = None
        # wall_n = 0
        
        # TODO: Add Kalman filter to each of the following
        num_wall_markers = count_wall_markers(markers)
        if num_wall_markers >= 2: # Averages Triangulation, Pose, and Kalman Filter
            self.position = utils.average_positions(
                utils.pose_estimation(markers),
                utils.triangulation(markers))
        elif num_wall_markers == 1: # Averages Pose and Kalman Filter
            self.position = utils.average_positions(
                utils.pose_estimation(markers))
        else: # Just Kalman Filter
            self.position = (None, None, None)
         
    def is_stuck(self):
        """Check is the robot is stuck"""
        #TODO: Complete Function
        return False
    
    def tick(self):
        """Called every tick"""

        self.update_objects() #TODO: Getting StopIteration errors
        self.stuck = self.is_stuck()

        if self.stuck:
            #TODO: Perform actions to unstick robot
            pass
        
        self.current_time = self.bot.time()
        self.delta_time = self.current_time - self.previous_time

        # Guard dt for first tick / weird timing
        dt = float(self.delta_time)
        if dt <= 1e-6:
            dt = 1e-3

        # # Kalman filter updates:
        # # 1) Sense: get markers and derived pose measurements
        # markers, tri_pose, wall_pose, wall_n = self.update_objects()

        # # 2) Predict+Update UKF using last motor command we actually sent
        # uL, uR = self.MotorDriver.get_powers() if self.MotorDriver else (0.0, 0.0)
        # localisation_tick(
        #     self.localiser,
        #     uL=uL,
        #     uR=uR,
        #     dt=self.delta_time,
        #     triangulation_pose=tri_pose,
        #     wall_pose=wall_pose,
        #     wall_marker_count=wall_n
        # )

        # # 3) Output pose estimate every tick
        # self.position = self.localiser.pose()
        # print(self.position)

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