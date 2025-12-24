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