from abc import ABC, abstractmethod

from model.boids.a_boid import ABoid
from model.world import World


class ABoidControl(ABC):
    """
    Abstract controller for a single boid.

    Has-a ABoid (the immutable model data). Subclasses encode different
    flight behaviors by implementing next_step().
    """

    def __init__(self, boid: ABoid):
        self.boid: ABoid = boid

    @abstractmethod
    def next_step(self, world: World, dt: float) -> 'ABoidControl':
        """
        Return a new controller representing this boid at the next time step.

        Reads neighbor positions from world (snapshot semantics — the caller
        passes the world *before* any boid in the current step has moved).
        """
