import numpy as np
class Rotation:
    def __init__(self, m): self.m = m
    @staticmethod
    def from_euler(order, angles, degrees=False):
        out = np.eye(3)
        for letter, a in zip(order, np.atleast_1d(np.asarray(angles, float))):
            turn = Rotation.from_rotvec(np.eye(3)["xyz".index(letter.lower())] * (np.radians(a) if degrees else a)).m
            out = out @ turn if letter.isupper() else turn @ out
        return Rotation(out)
    @staticmethod
    def from_rotvec(v):
        v = np.asarray(v, float); t = np.linalg.norm(v)
        if t == 0: return Rotation(np.eye(3))
        x, y, z = v / t; K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return Rotation(np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K)
    def as_matrix(self): return self.m
    def apply(self, v): return np.asarray(v, float) @ self.m.T
    def inv(self): return Rotation(self.m.T)
    def __mul__(self, o): return Rotation(self.m @ o.m)

    def as_euler(self, order, degrees=False):
        assert order == "zyx", order
        m = self.m
        out = np.array([np.arctan2(-m[0, 1], m[0, 0]), np.arcsin(np.clip(m[0, 2], -1, 1)), np.arctan2(-m[1, 2], m[2, 2])])
        return np.degrees(out) if degrees else out
