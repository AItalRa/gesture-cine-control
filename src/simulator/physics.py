import numpy as np

# Physical Constants
G = 9.80665  # Gravity (m/s^2)
RHO = 1.225  # Air density (kg/m^3) at sea level

# Drone Properties (Standard quadcopter)
MASS = 0.5          # kg
I_XX = 0.005        # kg*m^2
I_YY = 0.005        # kg*m^2
I_ZZ = 0.01        # kg*m^2

def get_gravity_vector():
    return np.array([0.0, 0.0, -G])