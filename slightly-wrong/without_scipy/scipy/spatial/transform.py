import numpy as np


class Rotation:
    def __init__(self, matrix):
        self.matrix = np.asarray(matrix, dtype=float)

    @classmethod
    def from_rotvec(cls, turn):
        turn = np.asarray(turn, dtype=float)
        angle = np.linalg.norm(turn)
        if angle == 0:
            return cls(np.eye(3))
        x, y, z = turn / angle
        across = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return cls(np.eye(3) + np.sin(angle) * across + (1 - np.cos(angle)) * across @ across)

    @classmethod
    def from_euler(cls, axes, angles, degrees=False):
        if not axes.islower():
            raise ValueError("only turns about fixed axes, in small letters")
        matrix = np.eye(3)
        for axis, angle in zip(axes, np.atleast_1d(angles)):
            turn = np.eye(3)["xyz".index(axis)] * (np.radians(angle) if degrees else angle)
            matrix = cls.from_rotvec(turn).matrix @ matrix
        return cls(matrix)

    def as_matrix(self):
        return self.matrix

    def apply(self, vectors):
        return np.asarray(vectors) @ self.matrix.T
