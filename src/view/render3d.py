import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 — registers the '3d' projection
from model.world import World


class Render3D:

    def __init__(self, world: World):
        self.fig = plt.figure(figsize=(9, 9))
        self.ax = self.fig.add_subplot(111, projection='3d')
        self.ax.set_xlim(0, world.width)
        self.ax.set_ylim(0, world.height)
        self.ax.set_zlim(0, world.depth)
        self.ax.set_xlabel('X')
        self.ax.set_ylabel('Y')
        self.ax.set_zlabel('Z')
        self.ax.set_title('Boids 3D')

        xs, ys, zs = self._positions(world)
        self._scatter = self.ax.scatter(xs, ys, zs, s=12, c='steelblue', alpha=0.75)

    def update_render(self, world: World):
        xs, ys, zs = self._positions(world)
        self._scatter._offsets3d = (xs, ys, zs)

    def artists(self):
        return (self._scatter,)

    def _positions(self, world: World):
        boids = list(world.boids.values())
        return (
            [b.current_position.x for b in boids],
            [b.current_position.y for b in boids],
            [b.current_position.z for b in boids],
        )
