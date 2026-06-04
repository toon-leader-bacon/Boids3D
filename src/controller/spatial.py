import math
from typing import List, Tuple

from model.boids.a_boid import ABoid
from model.common.vector import Vector


def toroidal_offset(a: Vector, b: Vector,
                    width: float, height: float, depth: float) -> Vector:
    """Shortest-path displacement vector from a to b under periodic boundaries."""
    def _wrap_delta(delta: float, length: float) -> float:
        if abs(delta) > length / 2:
            delta -= math.copysign(length, delta)
        return delta

    dx = _wrap_delta(b.x - a.x, width)
    dy = _wrap_delta(b.y - a.y, height)
    dz = _wrap_delta(b.z - a.z, depth)
    return Vector(dx, dy, dz)


def toroidal_distance(a: Vector, b: Vector,
                      width: float, height: float, depth: float) -> float:
    return toroidal_offset(a, b, width, height, depth).magnitude()


def get_neighbors(focal: ABoid,
                  all_boids,
                  perception_radius: float,
                  world_dims: Tuple[float, float, float],
                  wrap: bool) -> List[ABoid]:
    """Return all boids within perception_radius of focal, excluding focal itself."""
    width, height, depth = world_dims
    result = []
    for boid in all_boids:
        if boid.uuid == focal.uuid:
            continue
        if wrap:
            dist = toroidal_distance(focal.current_position, boid.current_position,
                                     width, height, depth)
        else:
            dist = (focal.current_position - boid.current_position).magnitude()
        if dist <= perception_radius:
            result.append(boid)
    return result
