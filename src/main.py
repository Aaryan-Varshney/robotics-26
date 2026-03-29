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
        self.wall_marker_missing_iterations = 0
        # self.last_uL = 0.0 # Latest left motor power
        # self.last_uR = 0.0 # Latest right motor power

        self.objects = {}
        self.position = None # TODO Determine where we want to start and initialise accordingly

        self.cubes_in_labotory = []
        self.cube_in_suction = False

        self.stuck = False
        self.is_moving = False
        self.complete_ret = None
        self.is_complete = False

        self.process_gen = self.process_generator()
        self.current_process = None

        self.is_simulated = bool(str(self.bot.mode) == "RobotMode.DEV")

        #TODO: Track Historic Objects?

    def process_generator(self):
        """Generates the processes to run"""
        #TODO: Complete Function (perhaps have different stragies that we can choose from?)
        
        """
        self.bot.sleep(2)
        markers = self.bot.camera.see()
        box_markers = [m for m in markers if m.id in constants.SAMPLES.SAMPLE_IDS]
        nearest_box = min(box_markers, key=lambda m: m.position.distance) if box_markers else None
        nearest_box = None
        if nearest_box:
            print(nearest_box.id)
            yield process.Move(self, marker_id = nearest_box.id, separation=400)#separation=constants.MOTORS.ALIGNMENT_DISTANCE)
        yield process.DumbMove(self, theta=0.42, dist=1400)
        """        
        # self.bot.sleep(2)
        # markers = self.bot.camera.see()
        # box_markers = [m for m in markers if m.id in constants.SAMPLES.SAMPLE_IDS]
        # nearest_box = min(box_markers, key=lambda m: m.position.distance) if box_markers else None
        # # nearest_box = None
        # if nearest_box:
        #     print(nearest_box.id)
        #     yield process.Move(self, marker_id = nearest_box.id, separation=300)#separation=constants.MOTORS.ALIGNMENT_DISTANCE)
        #     yield process.MoveUltrasound(self, sep=150)
        #     thet = utils.calculate_angle_to_coord(constants.WALLS.WALL_MARKER_POSITIONS[19], self.position)
        #     print(thet)
        #     yield process.DumbMove(self, theta=thet * 0.8)
        #     print("Finished turning towards wall marker hopefully")
        #     yield process.Move(self, marker_id=19, separation=300)
        #     print('finished moving towards wall marker hopefully')
        # else:
        #     print('No box detected, executing dumb move')
        #     yield process.DumbMove(self, theta=0.42, dist=1400)
        
        # process_list=[process.DumbMove(self, theta=0.2, dist=1400), process.DumbMove(self, dist=1000)]#, process.DumbMove(self, theta=np.pi/4), process.DumbMove(self, dist=-200)]
        # yield process.CustomGen(self, process_list)

        
    def update_objects(self):
        """Update objects the robot can see"""

        self.objects = {}
        markers = self.bot.camera.see()
        
        # Proposed change: if there are multiple markers with the same id, we take the one with the lowest absolute yaw value
        # This is useful for when we are aligning to a sample since we want to align to the one that is the most front on to us
        for marker in markers:
            id = marker.id
            if id not in self.objects:
                # First time seeing this id
                self.objects[id] = marker
            else:
                # Duplicate id, keep lowest absolute yaw
                existing = self.objects[id]
                if abs(marker.orientation.yaw) < abs(existing.orientation.yaw):
                    self.objects[id] = marker
        
        # Previous version of update objects that didn't filter which marker we took if there were multiple with the same id
        # for marker in markers:
        #     self.objects[marker.id] = marker

        return markers
    
    def update_position(self, dt):
        if dt == 0:
            markers = self.bot.camera.see()
            if len(markers) > 1:
                self.position = utils.triangulation(markers)
                # print("INITIAL POSITION CALCULATION (TRIANGULATION):", self.position)
            elif len(markers) == 1:
                self.position = utils.pose_estimation(markers)
                # print("INITIAL POSITION CALCULATION (POSE ESTIMATION):", self.position)
            else:
                print('URGENT - NO MARKERS DETECTED FOR INITIAL POSITION CALCULATION!!!')
            return self.position
        
        if dt <= 1e-6:
            dt = 1e-3

        # Kalman filter updates:
        # 1) Sense: get markers and then derive pose measurements in here
        markers = self.update_objects()
        
        # Measurements for the UKF:
        wall_pose = None
        tri_pose = None
        wall_n = 0

        # Only run pose_estimation if we can see wall markers
        wall_n = count_wall_markers(markers)
        if wall_n >= 2:
            # wall_pose = utils.pose_estimation(markers)
            # Triangulation not wired yet
            tri_pose = utils.triangulation(markers)
            self.wall_marker_missing_iterations = 0
        elif wall_n == 1:
            wall_pose = utils.pose_estimation(markers)
            self.wall_marker_missing_iterations = 0
        elif wall_n == 0:
            self.wall_marker_missing_iterations += 1

        # 2) Predict+Update UKF using last motor command we actually sent
        uL, uR = self.MotorDriver.get_powers() if self.MotorDriver else (0.0, 0.0)
        localisation_tick(
            self.localiser,
            uL=uL,
            uR=uR,
            dt=self.delta_time,
            triangulation_pose=tri_pose,
            wall_pose=wall_pose,
            wall_marker_count=wall_n
        )

        # 3) Output pose estimate every tick
        self.position = self.localiser.pose()
        print(f"Wall Markers Detected: {wall_n}, wall missing iterations: {self.wall_marker_missing_iterations}")
        print("POSITION CALCULATION:", self.position)
        return self.position
    
    def tick(self):
        """Called every tick"""
        self.update_objects()
        self.stuck = self.is_stuck() and False

        if self.stuck:
            # Moved the un-sticking logic to a separate function for clarity
            self.un_stick(self) # TODO: Do I need to pass self here?

        self.current_time = self.bot.time()
        self.delta_time = self.current_time - self.previous_time

        self.update_position(self.delta_time)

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
    
    def is_stuck(self):
        """Check is the robot is stuck"""
        if self.is_moving:
            # Takes 3 ultrasound readings (without sleeping?)
            readings = [self.UltrasoundDriver.read() for _ in range(3)]
            
            error_threshold = 0
            # Checks if the range of the readings is within error threshold
            if max(readings) - min(readings) <= error_threshold:
                #print("AAAAH IM STUCK!!!")
                return True

        #print("not stuck, readings:", readings)
        return False

    def un_stick(self):
        """Tries to un-stick the robot if it is stuck"""
        # TODO: Test?
        
        # Reverse
        temp_process = process.DumbMove(self, theta=0, dist=-200)
        while not temp_process.done():
            temp_process.tick()
        temp_process.complete()

        # Turn
        temp_process = process.DumbMove(self, theta=np.pi/4, dist=0)
        while not temp_process.done():
            temp_process.tick()
        temp_process.complete()

        # Wiggle
        wiggle_one = process.DumbMove(self, theta=np.pi/4, dist=0)
        wiggle_two = process.DumbMove(self, theta=-np.pi/4, dist=0)
        for _ in range(10):
            wiggle_one.tick()
            wiggle_two.tick()
        wiggle_one.complete()
        wiggle_two.complete()