from model.boids.standard_boid import StandardBoid
from model.common.vector import Vector


def test_with_state_returns_new_instance():
    boid = StandardBoid()
    updated = boid.with_state(Vector(1, 2, 3), Vector(4, 5, 6))
    assert updated is not boid


def test_with_state_preserves_uuid():
    boid = StandardBoid()
    updated = boid.with_state(Vector(1, 2, 3), Vector(0, 0, 0))
    assert updated.uuid == boid.uuid


def test_with_state_sets_position():
    boid = StandardBoid()
    pos = Vector(10, 20, 30)
    updated = boid.with_state(pos, Vector(0, 0, 0))
    assert updated.current_position.x == 10
    assert updated.current_position.y == 20
    assert updated.current_position.z == 30


def test_with_state_sets_velocity():
    boid = StandardBoid()
    vel = Vector(1, 2, 3)
    updated = boid.with_state(Vector(0, 0, 0), vel)
    assert updated.current_velocity.x == 1
    assert updated.current_velocity.y == 2
    assert updated.current_velocity.z == 3


def test_default_position_is_zero():
    boid = StandardBoid()
    assert boid.current_position.magnitude() == 0.0


def test_uuid_unique():
    a = StandardBoid()
    b = StandardBoid()
    assert a.uuid != b.uuid
