import random
import math
from typing import List

from controller.boids.a_boid_control import ABoidControl
from controller.boids.classic_boid import ClassicBoid
from model.boids.standard_boid import StandardBoid
from model.common.vector import Vector


def create_random_boids(count: int,
                        world_width: float,
                        world_height: float,
                        world_depth: float,
                        max_initial_speed: float = 50.0) -> List[ABoidControl]:
    controllers = []
    for _ in range(count):
        position = Vector(
            random.uniform(0, world_width),
            random.uniform(0, world_height),
            random.uniform(0, world_depth),
        )
        theta = random.uniform(0, 2 * math.pi)
        phi = math.acos(random.uniform(-1, 1))
        speed = random.uniform(0, max_initial_speed)
        velocity = Vector(
            speed * math.sin(phi) * math.cos(theta),
            speed * math.sin(phi) * math.sin(theta),
            speed * math.cos(phi),
        )
        boid = StandardBoid(initial_position=position, initial_velocity=velocity)
        controllers.append(ClassicBoid(boid))
    return controllers
