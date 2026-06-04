# Abstract Boid class

from abc import ABC, abstractmethod
import uuid as uuid_module

from model.common.vector import Vector, VectorFactory


class ABoid(ABC):
    """
    Abstract Boid class.
    """

    def __init__(self,
                 uuid: str = None,
                 initial_position: Vector = None,
                 initial_velocity: Vector = None):
        self.uuid: str = uuid or str(uuid_module.uuid4())
        self.current_position: Vector = initial_position or VectorFactory.zero()
        self.current_velocity: Vector = initial_velocity or VectorFactory.zero()

    @abstractmethod
    def with_state(self, new_position: Vector, new_velocity: Vector) -> 'ABoid':
        """Return a new boid with updated kinematics. UUID is preserved."""
