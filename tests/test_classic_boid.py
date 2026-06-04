from controller.boids.classic_boid import ClassicBoid
from model.boids.standard_boid import StandardBoid
from model.world import World
from model.common.vector import Vector


def make_world(controllers):
    boids = {ctrl.boid.uuid: ctrl.boid for ctrl in controllers}
    return World(1000, 1000, 1000, wrap_simulation=True, boids=boids)


def make_classic(x, y, z, vx=0.0, vy=0.0, vz=0.0):
    boid = StandardBoid(initial_position=Vector(x, y, z),
                        initial_velocity=Vector(vx, vy, vz))
    return ClassicBoid(boid)


def test_next_step_returns_new_instance():
    ctrl = make_classic(500, 500, 500)
    world = make_world([ctrl])
    result = ctrl.next_step(world, dt=0.01)
    assert result is not ctrl


def test_next_step_preserves_uuid():
    ctrl = make_classic(500, 500, 500)
    world = make_world([ctrl])
    result = ctrl.next_step(world, dt=0.01)
    assert result.boid.uuid == ctrl.boid.uuid


def test_next_step_returns_classic_boid():
    ctrl = make_classic(500, 500, 500)
    world = make_world([ctrl])
    result = ctrl.next_step(world, dt=0.01)
    assert isinstance(result, ClassicBoid)


def test_next_step_moves_boid_with_neighbor():
    # Boid with a close neighbor should move (separation kicks in)
    a = make_classic(500, 500, 500)
    b = make_classic(505, 500, 500)
    world = make_world([a, b])
    result = a.next_step(world, dt=0.1)
    original_pos = a.boid.current_position
    new_pos = result.boid.current_position
    # Position should have changed
    moved = (abs(new_pos.x - original_pos.x) > 1e-9 or
             abs(new_pos.y - original_pos.y) > 1e-9 or
             abs(new_pos.z - original_pos.z) > 1e-9)
    assert moved


def test_next_step_isolated_boid_drifts_with_velocity():
    # A boid with no neighbors just integrates its current velocity
    ctrl = make_classic(500, 500, 500, vx=10, vy=0, vz=0)
    world = make_world([ctrl])
    result = ctrl.next_step(world, dt=1.0)
    assert abs(result.boid.current_position.x - 510.0) < 1e-6
