from hardware_interface.base import HardwareInterface
from simulator.drone import Drone
import numpy as np

class SimulatorInterface(HardwareInterface):
    """
    Concrete implementation of HardwareInterface for the Drone simulator.
    """
    def __init__(self, dt: float = 0.01):
        super().__init__(dt)
        self.sim = Drone(dt=self.dt)

    @property
    def mass(self) -> float:
        return self.sim.mass

    def add_obstacle(self, position: list, radius: float, velocity: np.ndarray = None) -> None:
        """Adds an obstacle to the simulation."""
        self.sim.add_obstacle(np.array(position, dtype=np.float64), radius, velocity=velocity)

    def step(self) -> None:
        self.sim.step()

    def get_sensor_data(self) -> dict:
        # Forwarding to the simulator's internal method which returns noise-injected data.
        return self.sim.get_sensor_data()

    def apply_control(self, thrust: float, moments: list) -> None:
        # Convert moments to numpy array if necessary
        moments_arr = np.array(moments, dtype=np.float64)
        self.sim.apply_control(thrust=thrust, moments=moments_arr)
