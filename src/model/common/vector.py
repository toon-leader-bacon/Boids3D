# Vector class

import math
from typing import Optional, List, Tuple


class VectorFactory:

    @staticmethod
    def from_collection(values: List[float] | Tuple[float, float, float],
                        default_value: float = 0):
        return Vector(values[0] if len(values) > 0 else default_value,
                      values[1] if len(values) > 1 else default_value,
                      values[2] if len(values) > 2 else default_value)

    @staticmethod
    def unit_x():
        return Vector(1, 0, 0)

    @staticmethod
    def unit_y():
        return Vector(0, 1, 0)

    @staticmethod
    def unit_z():
        return Vector(0, 0, 1)

    @staticmethod
    def zero():
        return Vector(0, 0, 0)

    @staticmethod
    def one():
        return Vector(1, 1, 1)


class Vector:
    """
    A constant 3D vector class.

    All methods return a new vector (no modifications are made to the original vector).
    """

    def __init__(self, x: float, y: float, z: float):
        self.x: float = x
        self.y: float = y
        self.z: float = z
        self._magnitude: Optional[float] = None

    # region Operators

    def __add__(self, other):
        if isinstance(other, Vector):
            return Vector(self.x + other.x,
                          self.y + other.y,
                          self.z + other.z)
        else:
            raise ValueError("Cannot add a scalar to a vector")

    def __sub__(self, other):
        if isinstance(other, Vector):
            return Vector(self.x - other.x, self.y - other.y, self.z - other.z)
        else:
            raise ValueError("Cannot subtract a scalar from a vector")

    def __mul__(self, other):
        if isinstance(other, (int, float)):
            return Vector(self.x * other, self.y * other, self.z * other)
        if isinstance(other, Vector):
            return Vector(self.x * other.x, self.y * other.y, self.z * other.z)
        raise TypeError(f"Cannot multiply Vector by {type(other)}")

    def __rmul__(self, other):
        return self.__mul__(other)

    def __truediv__(self, other):
        if isinstance(other, (int, float)):
            if other == 0:
                raise ZeroDivisionError("Cannot divide Vector by zero")
            return Vector(self.x / other, self.y / other, self.z / other)
        if isinstance(other, Vector):
            return Vector(self.x / other.x, self.y / other.y, self.z / other.z)
        raise TypeError(f"Cannot divide Vector by {type(other)}")

    def __neg__(self):
        return Vector(-self.x, -self.y, -self.z)

    # endregion

    def magnitude(self):
        if self._magnitude is None:
            self._magnitude = math.sqrt(self.x ** 2 +
                                        self.y ** 2 +
                                        self.z ** 2)
        return self._magnitude

    def normalize(self, return_zero_if_zero=False):
        if self.magnitude() == 0:
            if return_zero_if_zero:
                return Vector(0, 0, 0)
            raise ValueError("Cannot normalize a zero vector")
        return self / self.magnitude()

    def dot(self, other):
        return self.x * other.x + \
            self.y * other.y + \
            self.z * other.z

    def cross(self, other):
        return Vector(self.y * other.z - self.z * other.y,
                      self.z * other.x - self.x * other.z,
                      self.x * other.y - self.y * other.x)
