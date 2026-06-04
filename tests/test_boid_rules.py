from controller.boid_rules import separation, alignment, cohesion, SEPARATION_RADIUS
from model.boids.standard_boid import StandardBoid
from model.common.vector import Vector, VectorFactory

DIMS = (1000.0, 1000.0, 1000.0)


def make_boid(x, y, z, vx=0.0, vy=0.0, vz=0.0):
    return StandardBoid(initial_position=Vector(x, y, z),
                        initial_velocity=Vector(vx, vy, vz))


# --- Separation ---

def test_separation_no_close_neighbors_returns_zero():
    focal = make_boid(500, 500, 500)
    far = make_boid(600, 500, 500)  # outside SEPARATION_RADIUS
    result = separation(focal, [far], SEPARATION_RADIUS, DIMS, wrap=False)
    assert result.magnitude() == 0.0


def test_separation_steers_away_from_neighbor():
    focal = make_boid(500, 500, 500)
    close = make_boid(510, 500, 500)  # neighbor to the +x side
    result = separation(focal, [close], SEPARATION_RADIUS, DIMS, wrap=False)
    # Should steer in -x direction (away from the neighbor)
    assert result.x < 0


def test_separation_closer_is_stronger():
    focal = make_boid(500, 500, 500)
    very_close = make_boid(505, 500, 500)
    less_close = make_boid(540, 500, 500)
    r1 = separation(focal, [very_close], SEPARATION_RADIUS, DIMS, wrap=False)
    r2 = separation(focal, [less_close], SEPARATION_RADIUS, DIMS, wrap=False)
    assert r1.magnitude() > r2.magnitude()


# --- Alignment ---

def test_alignment_empty_neighbors_returns_zero():
    focal = make_boid(500, 500, 500)
    result = alignment(focal, [])
    assert result.magnitude() == 0.0


def test_alignment_steers_toward_neighbor_heading():
    focal = make_boid(500, 500, 500, vx=0, vy=0, vz=0)
    neighbor = make_boid(510, 500, 500, vx=100, vy=0, vz=0)
    result = alignment(focal, [neighbor])
    assert result.x > 0  # should steer in +x direction


# --- Cohesion ---

def test_cohesion_empty_neighbors_returns_zero():
    focal = make_boid(500, 500, 500)
    result = cohesion(focal, [], DIMS, wrap=False)
    assert result.magnitude() == 0.0


def test_cohesion_steers_toward_neighbor():
    focal = make_boid(500, 500, 500)
    neighbor = make_boid(600, 500, 500)
    result = cohesion(focal, [neighbor], DIMS, wrap=False)
    assert result.x > 0  # should steer toward +x where neighbor is
