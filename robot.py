print("STATUS >> RUNNING ROBOT.py")

import sys
import os

current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.abspath(os.path.join(current_dir, ".."))
sys.path.append(project_root)

# from src import main

from src.main import LeBotJames


def main():

    bot = initialise()

    error_count = 0
    while True:

        try:
            finished = bot.tick()
            if finished:
                return bot

        except Exception as e:
            error_count += 1
            print(f"ERROR !! [x{error_count}] {e}")

            if error_count >= 50:
                print("STATUS >> Exceeded error threshold, restarting")
                bot = initialise()

        else:
            # reset count if no error
            error_count = 0

def initialise(existing = None):

    bot = LeBotJames(existing)

    from src.drivers.motor import MotorDriver
    from src.drivers.ultrasound import UltrasoundDriver
    # from src.drivers.servo import ServoDriver

    print("STATUS >> initialising drivers...")
    bot.MotorDriver = MotorDriver(bot.bot)
    bot.UltrasoundDriver = UltrasoundDriver(bot.bot)
    # bot.ServoDriver = ServoDriver(bot.bot)

    print("STATUS >> drivers initialised!")

    return bot


print("STATUS >> attempting to run main...")
bot = main()