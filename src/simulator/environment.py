import numpy as np
from simulator.physics import G

class Environment:
    def __init__(self):
        self.gravity = np.array([0.0, 0.0, -G])
        self.wind_force = np.array([0.0, 0.0, 0.0])

    def get_external_forces(self, position):
        return self.gravity + self.wind_force
