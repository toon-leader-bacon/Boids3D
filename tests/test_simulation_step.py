from controller.simulation_step import step_simulation
from controller.boids.classic_boid import ClassicBoid
from model.world import World
from model.boids.standard_boid import StandardBoid
from model.common.vector import Vector


def make_classic(x, y, z, vx=0.0, vy=0.0, vz=0.0):
    boid = StandardBoid(initial_position=Vector(x, y, z),
                        initial_velocity=Vector(vx, vy, vz))
    return ClassicBoid(boid)


def make_world(controllers):
    boids = {ctrl.boid.uuid: ctrl.boid for ctrl in controllers}
    return World(1000, 1000, 1000, wrap_simulation=True, boids=boids)


def test_step_preserves_boid_count():
    controllers = [make_classic(i * 100, 500, 500) for i in range(5)]
    world = make_world(controllers)
    new_controllers, new_world = step_simulation(controllers, world, dt=0.01)
    assert len(new_controllers) == 5
    assert len(new_world.boids) == 5


def test_step_preserves_uuids():
    controllers = [make_classic(i * 100, 500, 500) for i in range(3)]
    world = make_world(controllers)
    original_uuids = {ctrl.boid.uuid for ctrl in controllers}
    new_controllers, new_world = step_simulation(controllers, world, dt=0.01)
    assert {ctrl.boid.uuid for ctrl in new_controllers} == original_uuids
    assert set(new_world.boids.keys()) == original_uuids


def test_step_empty():
    world = make_world([])
    new_controllers, new_world = step_simulation([], world, dt=0.01)
    assert len(new_controllers) == 0
    assert len(new_world.boids) == 0


def test_step_snapshot_semantics():
    a = make_classic(500, 500, 500)
    b = make_classic(505, 500, 500)
    controllers = [a, b]
    world = make_world(controllers)
    new_controllers, new_world = step_simulation(controllers, world, dt=0.01)
    uuids = {ctrl.boid.uuid for ctrl in new_controllers}
    assert a.boid.uuid in uuids
    assert b.boid.uuid in uuids


def test_step_returns_new_world():
    controllers = [make_classic(500, 500, 500)]
    world = make_world(controllers)
    _, new_world = step_simulation(controllers, world, dt=0.01)
    assert new_world is not world
