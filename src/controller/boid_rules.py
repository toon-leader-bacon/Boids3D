from typing import List, Tuple

from model.boids.a_boid import ABoid
from model.common.vector import Vector, VectorFactory
from controller.spatial import toroidal_offset
from controller.physics import clamp_magnitude

SEPARATION_WEIGHT: float = 1.5
ALIGNMENT_WEIGHT: float = 1.0
COHESION_WEIGHT: float = 1.0

SEPARATION_RADIUS: float = 50.0
MAX_SPEED: float = 100.0
MAX_FORCE: float = 10.0
PERCEPTION_RADIUS: float = 150.0


def separation(focal: ABoid,
               neighbors: List[ABoid],
               sep_radius: float,
               world_dims: Tuple[float, float, float],
               wrap: bool) -> Vector:
    width, height, depth = world_dims
    steering = VectorFactory.zero()
    for neighbor in neighbors:
        if wrap:
            offset = toroidal_offset(neighbor.current_position,
                                     focal.current_position,
                                     width, height, depth)
        else:
            offset = focal.current_position - neighbor.current_position
        dist = offset.magnitude()
        if dist < sep_radius and dist > 0:
            steering = steering + offset.normalize() * (1.0 / dist)
    return clamp_magnitude(steering, MAX_FORCE)


def alignment(focal: ABoid, neighbors: List[ABoid]) -> Vector:
    if not neighbors:
        return VectorFactory.zero()
    avg_vel = VectorFactory.zero()
    for n in neighbors:
        avg_vel = avg_vel + n.current_velocity
    avg_vel = avg_vel * (1.0 / len(neighbors))
    if avg_vel.magnitude() == 0:
        return VectorFactory.zero()
    desired = avg_vel.normalize() * MAX_SPEED
    return clamp_magnitude(desired - focal.current_velocity, MAX_FORCE)


def cohesion(focal: ABoid,
             neighbors: List[ABoid],
             world_dims: Tuple[float, float, float],
             wrap: bool) -> Vector:
    if not neighbors:
        return VectorFactory.zero()
    width, height, depth = world_dims
    avg_offset = VectorFactory.zero()
    for n in neighbors:
        if wrap:
            avg_offset = avg_offset + toroidal_offset(focal.current_position,
                                                      n.current_position,
                                                      width, height, depth)
        else:
            avg_offset = avg_offset + (n.current_position - focal.current_position)
    avg_offset = avg_offset * (1.0 / len(neighbors))
    if avg_offset.magnitude() == 0:
        return VectorFactory.zero()
    desired = avg_offset.normalize() * MAX_SPEED
    return clamp_magnitude(desired - focal.current_velocity, MAX_FORCE)


def compute_steering(focal: ABoid,
                     neighbors: List[ABoid],
                     world_dims: Tuple[float, float, float],
                     wrap: bool) -> Vector:
    sep = clamp_magnitude(separation(focal, neighbors, SEPARATION_RADIUS, world_dims, wrap),
                          MAX_FORCE) * SEPARATION_WEIGHT
    aln = clamp_magnitude(alignment(focal, neighbors), MAX_FORCE) * ALIGNMENT_WEIGHT
    coh = clamp_magnitude(cohesion(focal, neighbors, world_dims, wrap),
                          MAX_FORCE) * COHESION_WEIGHT
    return sep + aln + coh
