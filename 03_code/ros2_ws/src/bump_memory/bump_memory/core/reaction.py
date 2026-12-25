"""Air Bumper recovery setpoint (baseline B1), paper Sec. V-A, Eqs. 6-7.

p_r = (w * G/|G| - (1 - w) * C) * R_d,  R_d = 2l
w   = l^3 (D - D*) / (D^3 (l - D*))  if l < D <= D*, else 0

C: unit vector from the vehicle to the contact. D, G: distance to the nearest mapped
obstacle and its gradient, from a map WITHOUT the collision marks (as in the paper).
"""
import numpy as np


def reaction_weight(dist, cage_radius, d_star):
    l = cage_radius
    if not l < dist <= d_star:
        return 0.0
    return l**3 * (dist - d_star) / (dist**3 * (l - d_star))


def reaction_offset(contact_dir, cage_radius, dist=np.inf, grad=None, d_star=None):
    """World-frame offset from the current position to the recovery position."""
    c = np.asarray(contact_dir, float)
    n = np.linalg.norm(c)
    if n < 1e-9:
        raise ValueError("contact direction is zero")
    c = c / n
    d_star = 5.0 * cage_radius if d_star is None else d_star
    w, g = 0.0, np.zeros(3)
    if grad is not None and np.linalg.norm(grad) > 1e-6:
        g = np.asarray(grad, float) / np.linalg.norm(grad)
        w = reaction_weight(dist, cage_radius, d_star)
    return (w * g - (1.0 - w) * c) * 2.0 * cage_radius
