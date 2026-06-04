from model.boids.a_boid import ABoid
from model.common.vector import Vector, VectorFactory


class StandardBoid(ABoid):

    def __init__(self, boid_uuid: str = None,
                 initial_position: Vector = None,
                 initial_velocity: Vector = None):
        super().__init__(uuid=boid_uuid,
                         initial_position=initial_position,
                         initial_velocity=initial_velocity)

    def with_state(self, new_position: Vector, new_velocity: Vector) -> 'StandardBoid':
        return StandardBoid(boid_uuid=self.uuid,
                            initial_position=new_position,
                            initial_velocity=new_velocity)
