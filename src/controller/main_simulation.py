from matplotlib.collections import PathCollection

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from model.world import World
from controller import boid_factory
from controller.simulation_step import step_simulation
from view.render3d import Render3D

DELTA_T_PER_STEP_S: float = 0.01
SIMULATION_WIDTH_M: float = 1000
SIMULATION_HEIGHT_M: float = 1000
SIMULATION_DEPTH_M: float = 1000
WRAP_SIMULATION: bool = True
SIMULATION_STEPS: int = 2000
STEPS_BETWEEN_VIEW_UPDATE: int = 10
N_BOIDS: int = 100


def main():
    controllers = boid_factory.create_random_boids(
        N_BOIDS, SIMULATION_WIDTH_M, SIMULATION_HEIGHT_M, SIMULATION_DEPTH_M
    )
    initial_boids = {ctrl.boid.uuid: ctrl.boid for ctrl in controllers}
    world = World(SIMULATION_WIDTH_M, SIMULATION_HEIGHT_M,
                  SIMULATION_DEPTH_M, WRAP_SIMULATION, initial_boids)
    renderer = Render3D(world)

    def animate(_frame) -> tuple[PathCollection]:
        nonlocal world, controllers
        for _ in range(STEPS_BETWEEN_VIEW_UPDATE):
            controllers, world = step_simulation(controllers, world, DELTA_T_PER_STEP_S)
        renderer.update_render(world)
        return renderer.artists()

    total_frames = SIMULATION_STEPS // STEPS_BETWEEN_VIEW_UPDATE
    _ani = FuncAnimation(renderer.fig, animate, frames=total_frames,
                         interval=33, blit=False)
    plt.show()


if __name__ == "__main__":
    main()
