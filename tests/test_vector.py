import math
import pytest
from model.common.vector import Vector, VectorFactory


def test_scalar_mul_right():
    v = Vector(1, 2, 3)
    result = v * 2.0
    assert result.x == 2.0 and result.y == 4.0 and result.z == 6.0


def test_scalar_mul_left():
    v = Vector(1, 2, 3)
    result = 2.0 * v
    assert result.x == 2.0 and result.y == 4.0 and result.z == 6.0


def test_scalar_div():
    v = Vector(2, 4, 6)
    result = v / 2.0
    assert result.x == 1.0 and result.y == 2.0 and result.z == 3.0


def test_div_by_zero_raises():
    with pytest.raises(ZeroDivisionError):
        Vector(1, 0, 0) / 0


def test_normalize_unit_magnitude():
    v = Vector(3, 4, 0)
    n = v.normalize()
    assert abs(n.magnitude() - 1.0) < 1e-9


def test_normalize_zero_raises():
    with pytest.raises(ValueError):
        VectorFactory.zero().normalize()


def test_normalize_zero_returns_zero_when_flag():
    result = VectorFactory.zero().normalize(return_zero_if_zero=True)
    assert result.magnitude() == 0.0


def test_neg():
    v = Vector(1, -2, 3)
    n = -v
    assert n.x == -1 and n.y == 2 and n.z == -3


def test_add():
    assert (Vector(1, 2, 3) + Vector(4, 5, 6)) == Vector(5, 7, 9)


def test_sub():
    assert (Vector(4, 5, 6) - Vector(1, 2, 3)) == Vector(3, 3, 3)


def test_dot():
    assert Vector(1, 0, 0).dot(Vector(0, 1, 0)) == 0
    assert Vector(1, 2, 3).dot(Vector(4, 5, 6)) == 32


def test_cross():
    result = Vector(1, 0, 0).cross(Vector(0, 1, 0))
    assert result.x == 0 and result.y == 0 and result.z == 1


# Vector equality helper used in tests above
def __eq__(self, other):
    if not isinstance(other, Vector):
        return NotImplemented
    return (abs(self.x - other.x) < 1e-9 and
            abs(self.y - other.y) < 1e-9 and
            abs(self.z - other.z) < 1e-9)


Vector.__eq__ = __eq__
