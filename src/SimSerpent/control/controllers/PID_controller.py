import numpy as np


class PIDController:
    """PID controller for simultaneously controlling multiple SISO systems."""

    def __init__(
        self, Kp: float, Ki: float, Kd: float, n: int, filter_time_const: float = 0
    ):
        """
        Args:
            Kp (float): Proportional gain.
            Ki (float): Integral gain.
            Kd (float): Derivative gain.
            n (int): Number of variables.
            filter_time_const (float): Time constant for derivative filtering.
        """
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.n = n
        self.r = np.zeros(n)
        self._integrals = np.zeros(n)
        self._filtered_derivatives = None
        self.prev_error = None
        self.filter_time_const = filter_time_const

    def set_reference(self, r: np.ndarray):
        """
        Set the reference values.

        Args:
            r (np.ndarray): Reference array.
        """
        assert len(r) == self.n
        self.r = r

    def tick(self, x: np.ndarray, dt: float) -> np.ndarray:
        """
        Update the controller and get control output.

        Args:
            x (np.ndarray): Current values.
            dt (float): Time step.

        Returns:
            np.ndarray: Control output.
        """
        assert len(x) == self.n
        error = self.r - x

        P = self.Kp * error

        self._integrals += dt * error
        I = self.Ki * self._integrals

        if self.prev_error is None:
            D = np.zeros(self.n)
        else:
            dedt = (error - self.prev_error) / dt if dt > 0 else 0
            if self._filtered_derivatives is None:
                self._filtered_derivatives = dedt
            else:
                alpha = 1 - np.exp(-dt / self.filter_time_const)
                self._filtered_derivatives += alpha * (
                    dedt - self._filtered_derivatives
                )
            D = self.Kd * self._filtered_derivatives

        self.prev_error = error
        return P + I + D
