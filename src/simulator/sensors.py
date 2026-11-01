import numpy as np
import random
from communication_real_world.blackbox_parser import BlackboxParser

class IMUSensor:
    def __init__(self, noise_std=0.01, bias_drift=0.001):
        self.noise_std = noise_std
        self.bias_drift = bias_drift
        self.bias = np.array([0.0, 0.0, 0.0])
        self.last_time = 0.0

    def update_bias(self, dt):
        self.bias += np.random.normal(0, self.bias_drift, size=3)

    def get_measurements(self, true_accel, true_gyro):
        noise_accel = np.random.normal(0, self.noise_std, size=3)
        noise_gyro = np.random.normal(0, self.noise_std, size=3)
        
        noisy_accel = true_accel + self.bias + noise_accel
        noisy_gyro = true_gyro + self.bias + noise_gyro
        
        return noisy_accel, noisy_gyro

class CameraSensor:
    def __init__(self, resolution=(640, 480), noise_level=0.05):
        self.resolution = resolution
        self.noise_level = noise_level

    def get_frame_metadata(self, drone_state_pos):
        # Returns metadata simulation
        return {
            "pose": drone_state_pos.copy(),
            "motion_blur": 0.01,
            "noise": np.random.normal(0, self.noise_level)
        }

class SensorSuite:
    def __init__(self, blackbox_file=None):
        self.imu = IMUSensor()
        self.camera = CameraSensor()
        self.blackbox = BlackboxParser(blackbox_file) if blackbox_file else None
        self.playback_mode = False

    def update(self, dt):
        if self.blackbox:
            self.playback_mode = True

    def get_sensor_data(self, timestamp, current_drone_state_pos):
        """
        If in playback mode, return data from Blackbox.
        Otherwise, return simulated noise.
        """
        if self.playback_mode and self.blackbox:
            data = self.black_box_data_at(timestamp)
            return {
                'accel': data['accel'],
                'gyro': data['gyro']
            }
        
        # Standard simulation mode
        # In a real sim, we'd use the drone's actual physics
        return {
            'accel': np.array([0, 0, -9.81]),
            'gyro': np.array([0, 0, 0])
        }

    def black_box_data_at(self, timestamp):
        return self.blackbox.get_data_at_time(timestamp)

