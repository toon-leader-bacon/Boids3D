from controller.physics import clamp_magnitude, wrap_position, integrate
from model.boids.standard_boid import StandardBoid
from model.common.vector import Vector

DIMS = (1000.0, 1000.0, 1000.0)


def test_clamp_reduces_long_vector():
    v = Vector(0, 0, 100)
    clamped = clamp_magnitude(v, 50.0)
    assert abs(clamped.magnitude() - 50.0) < 1e-9


def test_clamp_leaves_short_vector():
    v = Vector(0, 0, 30)
    clamped = clamp_magnitude(v, 50.0)
    assert abs(clamped.magnitude() - 30.0) < 1e-9


def test_wrap_position_positive_overflow():
    pos = wrap_position(Vector(1010, 500, 500), 1000, 1000, 1000)
    assert abs(pos.x - 10.0) < 1e-9


def test_wrap_position_negative():
    pos = wrap_position(Vector(-10, 500, 500), 1000, 1000, 1000)
    assert abs(pos.x - 990.0) < 1e-9


def test_integrate_updates_position():
    boid = StandardBoid(initial_position=Vector(0, 0, 0),
                        initial_velocity=Vector(10, 0, 0))
    result = integrate(boid, Vector(0, 0, 0), dt=1.0,
                       world_dims=DIMS, wrap=False, max_speed=100.0)
    assert abs(result.current_position.x - 10.0) < 1e-9


def test_integrate_applies_acceleration():
    boid = StandardBoid(initial_position=Vector(0, 0, 0),
                        initial_velocity=Vector(0, 0, 0))
    result = integrate(boid, Vector(10, 0, 0), dt=1.0,
                       world_dims=DIMS, wrap=False, max_speed=100.0)
    assert abs(result.current_velocity.x - 10.0) < 1e-9


def test_integrate_clamps_speed():
    boid = StandardBoid(initial_position=Vector(0, 0, 0),
                        initial_velocity=Vector(90, 0, 0))
    result = integrate(boid, Vector(20, 0, 0), dt=1.0,
                       world_dims=DIMS, wrap=False, max_speed=100.0)
    assert result.current_velocity.magnitude() <= 100.0 + 1e-9


def test_integrate_wraps_position():
    boid = StandardBoid(initial_position=Vector(995, 0, 0),
                        initial_velocity=Vector(10, 0, 0))
    result = integrate(boid, Vector(0, 0, 0), dt=1.0,
                       world_dims=DIMS, wrap=True, max_speed=100.0)
    assert result.current_position.x < 100.0
