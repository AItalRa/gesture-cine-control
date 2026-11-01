import sys, os
sys.path.append(os.path.abspath(os.path.dirname(__file__)))
import numpy as np
from simulator.drone import Drone

sim = Drone(dt=0.1)
obs_pos = np.array([1.0, 1.0, 1.0])
obs_radius = 0.5

print(f"Adding obstacle at {obs_pos}")
sim.add_obstacle(obs_pos, obs_radius)
print("Successfully added obstacle.")

sim.get_sensor_data()
print("Successfully called get_sensor_data()")
