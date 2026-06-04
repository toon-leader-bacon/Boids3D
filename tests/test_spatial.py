import math
from controller.spatial import toroidal_distance, toroidal_offset, get_neighbors
from model.boids.standard_boid import StandardBoid
from model.common.vector import Vector

W, H, D = 1000.0, 1000.0, 1000.0
DIMS = (W, H, D)


def make_boid(x, y, z, vx=0, vy=0, vz=0):
    return StandardBoid(initial_position=Vector(x, y, z),
                        initial_velocity=Vector(vx, vy, vz))


def test_toroidal_distance_short_path():
    # x=10 and x=990 are 20 apart in a 1000-wide world, not 980
    a = Vector(10, 500, 500)
    b = Vector(990, 500, 500)
    assert abs(toroidal_distance(a, b, W, H, D) - 20.0) < 1e-9


def test_toroidal_distance_same_side():
    a = Vector(100, 200, 300)
    b = Vector(150, 200, 300)
    assert abs(toroidal_distance(a, b, W, H, D) - 50.0) < 1e-9


def test_toroidal_offset_wraps_x():
    a = Vector(10, 0, 0)
    b = Vector(990, 0, 0)
    offset = toroidal_offset(a, b, W, H, D)
    # Shortest path: -20 in x (go left, wrapping through 0)
    assert abs(offset.x - (-20.0)) < 1e-9


def test_toroidal_offset_no_wrap_needed():
    a = Vector(100, 0, 0)
    b = Vector(200, 0, 0)
    offset = toroidal_offset(a, b, W, H, D)
    assert abs(offset.x - 100.0) < 1e-9


def test_get_neighbors_returns_within_radius():
    focal = make_boid(500, 500, 500)
    near = make_boid(510, 500, 500)
    far = make_boid(700, 500, 500)
    all_boids = {focal.uuid: focal, near.uuid: near, far.uuid: far}
    result = get_neighbors(focal, all_boids.values(), 50.0, DIMS, wrap=False)
    assert near in result
    assert far not in result


def test_get_neighbors_excludes_self():
    focal = make_boid(500, 500, 500)
    all_boids = {focal.uuid: focal}
    result = get_neighbors(focal, all_boids.values(), 9999.0, DIMS, wrap=False)
    assert focal not in result


def test_get_neighbors_empty_when_none_close():
    focal = make_boid(500, 500, 500)
    other = make_boid(900, 900, 900)
    all_boids = {focal.uuid: focal, other.uuid: other}
    result = get_neighbors(focal, all_boids.values(), 10.0, DIMS, wrap=False)
    assert result == []


def test_get_neighbors_wraps():
    focal = make_boid(5, 500, 500)
    # 995 is 10 away under wrap
    near = make_boid(995, 500, 500)
    all_boids = {focal.uuid: focal, near.uuid: near}
    result = get_neighbors(focal, all_boids.values(), 20.0, DIMS, wrap=True)
    assert near in result
