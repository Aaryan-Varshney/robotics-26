from abc import ABC, abstractmethod
import numpy as np

from src.utils import *

from src.constants_real import *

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
        
    def tick(self):
        