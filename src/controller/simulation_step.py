from typing import List, Tuple

from controller.boids.a_boid_control import ABoidControl
from model.world import World


def step_simulation(controllers: List[ABoidControl],
                    world: World,
                    dt: float) -> Tuple[List[ABoidControl], World]:
    """
    Pure function: advances all boid controllers by one time step.

    All controllers read from the same world snapshot before any are updated.
    Returns the new controller list and the world rebuilt from their updated boids.
    """
    new_controllers = [ctrl.next_step(world, dt) for ctrl in controllers]
    new_boids = {ctrl.boid.uuid: ctrl.boid for ctrl in new_controllers}
    new_world = World(world.width, world.height, world.depth, world.wrap_simulation, new_boids)
    return new_controllers, new_world
