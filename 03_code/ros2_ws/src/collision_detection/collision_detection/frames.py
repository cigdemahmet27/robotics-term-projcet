"""Small frame-conversion helpers used by the detector nodes."""

from typing import Sequence, Tuple


Vector = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


def rotate_vector(vector: Sequence[float], quaternion: Sequence[float]) -> Vector:
    """Rotate a vector by an xyzw quaternion."""
    x, y, z = (float(value) for value in vector)
    qx, qy, qz, qw = (float(value) for value in quaternion)

    # q * [v, 0] * conjugate(q), expanded without a dependency on tf2.
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + qy * tz - qz * ty,
        y + qw * ty + qz * tx - qx * tz,
        z + qw * tz + qx * ty - qy * tx,
    )


def inverse_rotate_vector(
    vector: Sequence[float], quaternion: Sequence[float]
) -> Vector:
    """Rotate a world-frame vector into the body frame."""
    qx, qy, qz, qw = (float(value) for value in quaternion)
    return rotate_vector(vector, (-qx, -qy, -qz, qw))
