import numpy as np
from typing import List, Dict, Any

class Target:
    def __init__(self, position: np.ndarray, velocity: np.ndarray):
        self.position = position.copy()
        self.velocity = velocity.copy()

    def update(self, dt: float):
        self.position += self.velocity * dt

class Obstacle:
    def __init__(self, position: np.ndarray, radius: float, velocity: np.ndarray = None):
        self.position = position.copy()
        self.radius = radius
        self.velocity = velocity if velocity is not None else np.zeros(3)

    def update(self, dt: float):
        self.position += self.velocity * dt

class ObstacleList:
    def __init__(self):
        self.obstacles: List[Obstacle] = []
    def add(self, obstacle: Obstacle):
        self.obstacles.append(obstacle)
    def update(self, dt: float):
        for obs in self.obstacles:
            obs.update(dt)

class DroneSimulator:
    def __init__(self, dt: float = 0.01):
        # Mass and physical properties
        self._mass_val = 0.15 # kg (DJI Neo 2)
        self.mass = self._mass_val
        
        # State vectors
        self.pos = np.array([0.0, 0.0, 1.5], dtype=np.float64)      # m
        self.vel = np.array([0.0, 0.0, 0.0], dtype=np.float64)      # m/s
        self.att = np.array([0.0, 0.0, 0.0], dtype=np.float64)      # rad (roll, pitch, yaw)
        self.ang_vel = np.array([0.0, 0.0, 0.0], dtype=np.float64)  # rad/s (p, q, r)
        
        self.gravity_force = np.array([0.0, 0.0, -9.81 * self._mass_val], dtype=np.float64) # N
        self.drag_coeff = 0.1 
        # Inertia: significantly lower for a 150g quadcopter
        self.inertia = np.array([0.002, 0.002, 0.005]) # kg*m^2
        self.damping_coeff = np.array([0.01, 0.01, 0.01]) # Added explicit damping
        
        self.is_active = True
        self.is_crashed = False

        # Environmental Constraints
        self.floor_height = 0.0  
        self.bounds_min = np.array([-10.0, -10.0, 0.0])
        self.bounds_max = np.array([10.0, 10.0, 5.0])
        
        # Obstacles list
        self.obstacles: List[Obstacle] = []
        self.target: Target = None 
        
        self._body_thrust = 0.0
        self._moments = np.array([0.0, 0.0, 0.0])
        self._dt = dt

    def set_target(self, position: np.ndarray, velocity: np.ndarray):
        self.target = Target(position, velocity)

    def add_obstacle(self, position: np.ndarray, radius: float, velocity: np.ndarray = None):
        self.obstacles.append(Obstacle(position, radius, velocity))

    def get_sensor_data(self, noise_level: float = 0.05) -> Dict[str, Any]:
        motion_noise = np.linalg.norm(self.vel) * 0.05 + np.linalg.norm(self.ang_vel) * 0.1
        dynamic_noise = noise_level + motion_noise

        obstacle_info = []
        for obs in self.obstacles:
            obstacle_info.append({
                "position": obs.position + np.random.normal(0, 0.01, 3),
                "radius": obs.radius
            })

        target_info = None
        if self.target:
            target_info = {
                "position": self.target.position + np.random.normal(0, 0.05, 3),
                "confidence": max(0.0, min(1.0, 1.0 - (motion_noise * 2)))
            }

        return {
            "pos": self.pos + np.random.normal(0, dynamic_noise * 0.1, 3),
            "vel": self.vel + np.random.normal(0, dynamic_noise * 0.1, 3),
            "att": self.att + np.random.normal(0, dynamic_noise * 0.01, 3),
            "ang_vel": self.ang_vel + np.random.normal(0, dynamic_noise * 0.01, 3),
            "imu_accel": (self.gravity_force / self.mass) + np.random.normal(0, dynamic_noise * 0.1, 3),
            "noise_level": dynamic_noise,
            "obstacles": obstacle_info,
            "target_detection": target_info
        }

    def _get_rotation_matrix(self):
        phi, theta, psi = self.att # roll, pitch, yaw
        R_z = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1]])
        R_y = np.array([[np.cos(theta),  0, np.sin(theta)], [0, 1, 0], [-np.sin(theta), 0, np.cos(theta)]])
        R_x = np.array([[1, 0, 0], [0, np.cos(phi), -np.sin(phi)], [0, np.sin(phi), np.cos(phi)]])
        return R_z @ R_y @ R_x

    def step(self):
        if not self.is_active or self.is_crashed:
            return

        # Update Obstacles & Target
        if self.target:
            self.target.update(self._dt)
        for obs in self.obstacles:
            obs.update(self._dt)

        R = self._get_rotation_matrix()
        world_thrust = R @ np.array([0.0, 0.0, self._body_thrust])
        drag_force = -self.drag_coeff * np.linalg.norm(self.vel) * self.vel
        total_force = self.gravity_force + world_thrust + drag_force
        
        acceleration = total_force / self.mass
        self.vel += acceleration * self._dt
        self.pos += self.vel * self._dt

        # Angular dynamics: Moments in body frame
        # angular_accel = (Torque - Damping) / Inertia
        total_moment = self._moments - (self.ang_vel * self.damping_coeff)
        angular_accel = total_moment / self.inertia
        self.ang_vel += angular_accel * self._dt
        self.att += self.ang_vel * self._dt

        # Collision Check: Obstacles
        for obs in self.obstacles:
            if np.linalg.norm(self.pos - obs.position) <= obs.radius:
                print(f"COLLISION DETAILED AT {self.pos} (Obstacle)!")
                self.is_crashed = True
        
        # Collision Check: Floor and Bounds
        if self.pos[2] <= self.floor_height:
            self.pos[2] = self.floor_height
            if abs(self.vel[2]) > 0.1:
                print(f"GROUND IMPACT AT {self.pos}!")
            self.vel[2] = 0 

        if np.any(self.pos < self.bounds_min) or np.any(self.pos > self.bounds_max):
            print(f"OUT OF BOUNDS DETAILED AT {self.pos}!")
            self.is_crashed = True
        
        # Reset buffers for next step
        self._body_thrust = 0.0
        self._moments = np.array([0.0, 0.0, 0.0])

    def apply_control(self, thrust: float, moments: np.ndarray):
        if self.is_crashed: return 
        self._body_thrust = thrust
        self._moments = moments

if __name__ == "__main__":
    sim = DroneSimulator(dt=0.1)
    hover_thrust = sim.mass * 9.81 
    for i in range(50):
        sim.apply_control(thrust=hover_thrust, moments=np.array([0.0, 0.0, 0.0]))
        sim.step()
        print(f"Step {i:02} | Pos (Z): {sim.pos[2]:.4f} | Att: {sim.att}")
