import numpy as np

class ConstantTorqueController:
    """Controller that applies constant torque to all joints."""

    def __init__(self, snake_description: dict, torque: float):
        """
        Args:
            snake_description (dict): Description of the snake.
            torque (float): The constant torque value to apply.
        """
        self.n_links = snake_description.get("n_links")
        self.torque = torque

    def calculate_torques(self, t: float) -> np.ndarray:
        """
        Calculates torques for the joints.

        Args:
            t (float): Time (unused).

        Returns:
            np.ndarray: Array of torques.
        """
        return np.ones(self.n_links - 1) * self.torque