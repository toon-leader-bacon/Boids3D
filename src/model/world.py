""" The model of the world. """

from typing import Dict, Optional
from model.boids.a_boid import ABoid


class World:
    """ The model of the world. """

    def __init__(self, width: float, height: float, depth: float,
                 wrap_simulation: bool = True,
                 boids: Optional[Dict[str, ABoid]] = None):
        self.width: float = width
        self.height: float = height
        self.depth: float = depth
        self.wrap_simulation: bool = wrap_simulation
        self.boids: Dict[str, ABoid] = boids if boids is not None else {}
