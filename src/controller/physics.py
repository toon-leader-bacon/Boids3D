from typing import Tuple

from model.boids.a_boid import ABoid
from model.common.vector import Vector


def clamp_magnitude(v: Vector, max_magnitude: float) -> Vector:
    mag = v.magnitude()
    if mag > max_magnitude and mag > 0:
        return v * (max_magnitude / mag)
    return v


def wrap_position(pos: Vector, width: float, height: float, depth: float) -> Vector:
    return Vector(pos.x % width, pos.y % height, pos.z % depth)


def integrate(boid: ABoid,
              acceleration: Vector,
              dt: float,
              world_dims: Tuple[float, float, float],
              wrap: bool,
              max_speed: float) -> ABoid:
    width, height, depth = world_dims
    new_velocity = clamp_magnitude(boid.current_velocity + acceleration * dt, max_speed)
    new_position = boid.current_position + new_velocity * dt
    if wrap:
        new_position = wrap_position(new_position, width, height, depth)
    return boid.with_state(new_position, new_velocity)
