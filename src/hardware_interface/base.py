from abc import ABC, abstractmethod
import numpy as np

class HardwareInterface(ABC):
    """
    Abstract Base Class defining the interface between the Autonomous Agent 
    and the physical (or simulated) drone.
    """

    def __init__(self, dt: float):
        self.dt = dt

    @abstractmethod
    def step(self) -> None:
        """Advance the hardware/simulation state by one time step."""
        pass

    @abstractmethod
    def get_sensor_data(self) -> dict:
        """
        Retrieve the latest sensor readings.
        Expected return format:
        {
            'pos': np.array([x, y, z]),
            'att': np.array([roll, pitch, yaw]),
            'gyro': np.array([gx, gy, gz]),
            'accel': np.array([ax, ay, az])
        }
        """
        pass

    @abstractmethod
    def apply_control(self, thrust: float, moments: np.array) -> None:
        """
        Send control commands to the hardware/simulator.
        Args:
            thrust: Total lift force (N).
            moments: 3-element array [roll_torque, pitch_torque, yaw_torque].
        """
        pass

    @property
    @abstractmethod
    def mass(self) -> float:
        """Return the drone's mass in kg."""
        pass
