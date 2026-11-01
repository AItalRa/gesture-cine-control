import numpy as np

class TrajectoryPlanner:
    """
    Generates smooth trajectories using cubic splines for cinematic movement.
    """
    @staticmethod
    def generate_orbit(start_pos, target_pos, radius, duration, speed=1.0):
        """
        Generates an orbital trajectory around a target.
        """
        t = np.linspace(0, duration, int(duration * 100))
        trajectory = []
        
        for i, time_step in enumerate(t):
            angle = speed * time_step
            # Calculate position on a circle in the XY plane
            offset = np.array([
                radius * np.cos(angle),
                radius * np.sin(angle),
                0.0
            ])
            pos = target_pos + offset
            trajectory.append((time_step, pos))
            
        return trajectory

    @staticmethod
    def generate_dolly(start_pos, end_pos, duration):
        """
        Generates a smooth dolly movement (linear interpolation for simplicity in prototype).
        """
        t = np.linspace(0, duration, int(duration * 100))
        trajectory = []
        
        for time_step in t:
            # Simple linear interpolation (can be upgraded to cubic spline)
            fraction = time_step / duration
            pos = start_pos + (end_pos - start_pos) * fraction
            trajectory.append((time_step, pos))
            
        return trajectory

