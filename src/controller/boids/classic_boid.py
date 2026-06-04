from controller import physics, spatial
from controller.boid_rules import (MAX_SPEED, PERCEPTION_RADIUS,
                                   compute_steering)
from controller.boids.a_boid_control import ABoidControl
from model.boids.a_boid import ABoid
from model.world import World


class ClassicBoid(ABoidControl):
    """
    Boid driven by the three classic Reynolds rules:
    separation, alignment, and cohesion.
    """

    def __init__(self, boid: ABoid):
        super().__init__(boid)

    def next_step(self, world: World, dt: float) -> 'ClassicBoid':
        dims = (world.width, world.height, world.depth)
        neighbors = spatial.get_neighbors(
            self.boid, world.boids.values(),
            PERCEPTION_RADIUS, dims, world.wrap_simulation
        )
        acceleration = compute_steering(self.boid, neighbors, dims, world.wrap_simulation)
        new_boid = physics.integrate(
            self.boid, acceleration, dt, dims, world.wrap_simulation, MAX_SPEED
        )
        return ClassicBoid(new_boid)
