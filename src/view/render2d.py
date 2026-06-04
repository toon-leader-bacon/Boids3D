""" Simple view that renders one slice of the world in 2d. """

from model.world import World


SLICE_INDEX_X: int = 0
SLICE_INDEX_Y: int = 1
SLICE_INDEX_Z: int = 2


class Render2D:
    """ Simple view that renders one slice of the world in 2d. """

    def __init__(self, slice_index: int = SLICE_INDEX_Z):
        """Initialize the render.
        """
        self.slice_index: int = slice_index

    def update_render(self, world: World):
        """Render the world.
        """
        raise NotImplementedError("Not implemented")
