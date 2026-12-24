import numpy as np


def rotation(rv):
    x, y, z = rv
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    angle = np.linalg.norm(rv)
    return (
        np.eye(3)
        + np.sinc(angle / np.pi) * k
        + 0.5 * np.sinc(angle / (2 * np.pi)) ** 2 * (k @ k)
    )
