import numpy as np
from typing import List
from simulator.physics import MASS, I_XX, I_YY, I_ZZ, G

class Obstacle:
    def __init__(self, position: np.ndarray, radius: float, velocity: np.ndarray = None):
        self.position = position.copy()
        self.radius = radius
        self.velocity = velocity if velocity is not None else np.zeros(3)

    def update(self, dt: float):
        self.position += self.velocity * dt

class Drone:
    def __init__(self, dt: float = 0.01):
        self._dt = dt
        self._initialized = False
        # True State
        self.pos = np.array([0.0, 0.0, 1.5])
        self.vel = np.array([0.0, 0.0, 0.0])
        self.angles = np.array([0.0, 0.0, 0.0]) # roll (phi), pitch (theta), yaw (psi)
        self.ang_vel = np.array([0.0, 0.0, 0.0])
        
        # Control Inputs
        self.thrust = MASS * G # Default hover
        self.torques = np.array([0.0, 0.0, 0.0]) # [roll_torque, pitch_torque, yaw_torque]
        
        self.mass = MASS
        self.inertia = np.diag([I_XX, I_YY, I_ZZ])
        self.inv_inertia = np.linalg.inv(self.inertia)

        self.drag_coeff = 0.1
        self.damping_coeff = np.array([0.01, 0.01, 0.01])

        # Environment
        self.floor_height = 0.0
        self.bounds_min = np.array([-10.0, -10.0, 0.0])
        self.bounds_max = np.array([10.0, 10.0, 5.0])
        self.obstacles: List[Obstacle] = []
        self.is_crashed = False

    def add_obstacle(self, position: np.ndarray, radius: float, velocity: np.ndarray = None):
        self.obstacles.append(Obstacle(position, radius, velocity))

    def _get_rotation_matrix(self):
        phi, theta, psi = self.angles
        R_z = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1]])
        R_y = np.array([[np.cos(theta), 0, np.sin(theta)], [0, 1, 0], [-np.sin(theta), 0, np.cos(theta)]])
        R_x = np.array([[1, 0, 0], [0, np.cos(phi), -np.sin(phi)], [0, np.sin(phi), np.cos(phi)]])
        return R_z @ R_y @ R_x

    def update(self, dt, **kwargs):
        """Updates physics based on current thrust and torques using Euler equations."""
        if self.is_crashed:
            return

        for obs in self.obstacles:
            obs.update(dt)

        R = self._get_rotation_matrix()
        
        # 1. Forces (Thrust is along Body-Z)
        f_body = np.array([0.0, 0.0, self.thrust])
        f_world = R @ f_body - self.mass * np.array([0, 0, G])
        drag_force = -self.drag_coeff * np.linalg.norm(self.vel) * self.vel
        
        # Linear acceleration (World frame)
        accel_world = (f_world + drag_force) / self.mass
        
        # 2. Rotational Dynamics (Euler Equations)
        omega = self.ang_vel
        gyroscopic_term = np.cross(omega, self.inertia @ omega)
        total_moment = self.torques - (omega * self.damping_coeff)
        alpha = self.inv_inertia @ (total_moment - gyroscopic_term)
        
        # 3. Integration
        self.vel += accel_world * dt
        self.pos += self.vel * dt
        self.ang_vel += alpha * dt
        self.angles += self.ang_vel * dt

        # 4. Collision checks
        for obs in self.obstacles:
            if np.linalg.norm(self.pos - obs.position) <= obs.radius:
                self.is_crashed = True

        if self.pos[2] <= self.floor_height:
            self.pos[2] = self.floor_height
            self.vel[2] = 0

        if np.any(self.pos < self.bounds_min) or np.any(self.pos > self.bounds_max):
            self.is_crashed = True

        # Reset control buffers for next step
        self.thrust = MASS * G
        self.torques = np.array([0.0, 0.0, 0.0])

    def apply_control(self, thrust: float, torques: np.ndarray = None, moments: np.ndarray = None):
        if self.is_crashed:
            return
        self.thrust = thrust
        self.torques = torques if torques is not None else (moments if moments is not None else np.zeros(3))

    @property
    def position(self) -> np.ndarray:
        return self.pos

    @property
    def att(self) -> np.ndarray:
        return self.angles

    def step(self):
        self.update(self._dt)

    def get_sensor_data(self, noise_level: float = 0.05) -> dict:
        motion_noise = np.linalg.norm(self.vel) * 0.05 + np.linalg.norm(self.ang_vel) * 0.1
        dynamic_noise = noise_level + motion_noise

        obstacle_info = []
        for obs in self.obstacles:
            obstacle_info.append({
                "position": obs.position + np.random.normal(0, 0.01, 3),
                "radius": obs.radius
            })

        return {
            "pos": self.pos + np.random.normal(0, dynamic_noise * 0.1, 3),
            "vel": self.vel + np.random.normal(0, dynamic_noise * 0.1, 3),
            "att": self.angles + np.random.normal(0, dynamic_noise * 0.01, 3),
            "ang_vel": self.ang_vel + np.random.normal(0, dynamic_noise * 0.01, 3),
            "imu_accel": (-self.mass * np.array([0, 0, G]) / self.mass) + np.random.normal(0, dynamic_noise * 0.1, 3),
            "noise_level": dynamic_noise,
            "obstacles": obstacle_info,
        }

    def get_state(self):
        return {
            'pos': self.pos.copy(),
            'vel': self.vel.copy(),
            'angles': self.angles.copy(),
            'ang_vel': self.ang_vel.copy()
        }
