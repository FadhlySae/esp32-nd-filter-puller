"""Implementasi PID controller diskrit untuk kendali sudut filter ND."""

from dataclasses import dataclass


@dataclass
class PIDState:
    integral: float = 0.0
    prev_error: float = 0.0
    output_angle_deg: float = 0.0
    initialized: bool = False


class NDPIDController:
    """
    Kontroler PID dengan:
    - Konvensi error = lum_target - lum_measured
    - Polaritas terbalik (lum terlalu terang -> error negatif -> sudut ND naik)
    - Deadband untuk meredam backlash & noise frame
    - Anti-windup (clamping integral) dan output clamping [min_angle, max_angle]
    - Slew-rate limit per tick agar gerakan halus pada 5-10 Hz
    """

    def __init__(
        self,
        kp: float = 0.22,
        ki: float = 0.08,
        kd: float = 0.0,
        min_angle_deg: float = 0.0,
        max_angle_deg: float = 90.0,
        deadband_lum: float = 3.0,
        max_step_deg: float = 5.0,
        initial_angle_deg: float = 0.0,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_angle_deg = min_angle_deg
        self.max_angle_deg = max_angle_deg
        self.deadband_lum = deadband_lum
        self.max_step_deg = max_step_deg
        self.state = PIDState(output_angle_deg=initial_angle_deg)

    def reset(self, initial_angle_deg: float = 0.0) -> None:
        self.state = PIDState(output_angle_deg=initial_angle_deg)

    def update(self, target_lum: float, measured_lum: float, dt: float) -> tuple[float, float]:
        """
        Hitung sudut target ND baru (derajat).
        Mengembalikan tuple: (target_angle_deg, error_lum).
        """
        if dt <= 0.0:
            return self.state.output_angle_deg, target_lum - measured_lum

        error = target_lum - measured_lum  # negatif = terlalu terang -> perlu ND lebih gelap (+)

        if abs(error) <= self.deadband_lum:
            self.state.prev_error = error
            return self.state.output_angle_deg, error

        # Polaritas aktuator ND: u_err > 0 berarti sudut ND harus naik
        u_err = -error

        p_term = self.kp * u_err

        # Derivative term (biasanya Kd = 0 pada 5-10 Hz)
        if self.state.initialized:
            d_term = self.kd * ((-error) - (-self.state.prev_error)) / dt
        else:
            d_term = 0.0
            self.state.initialized = True

        # Integral dengan conditional integration (anti-windup)
        candidate_integral = self.state.integral + u_err * dt
        raw_output = p_term + (self.ki * candidate_integral) + d_term

        clamped_output = max(self.min_angle_deg, min(self.max_angle_deg, raw_output))

        # Perbarui integral hanya jika tidak memperparah saturasi
        is_saturated_high = raw_output > self.max_angle_deg and u_err > 0
        is_saturated_low = raw_output < self.min_angle_deg and u_err < 0
        if not (is_saturated_high or is_saturated_low):
            self.state.integral = candidate_integral

        # Slew-rate limiter
        delta = clamped_output - self.state.output_angle_deg
        if delta > self.max_step_deg:
            clamped_output = self.state.output_angle_deg + self.max_step_deg
        elif delta < -self.max_step_deg:
            clamped_output = self.state.output_angle_deg - self.max_step_deg

        self.state.output_angle_deg = clamped_output
        self.state.prev_error = error
        return clamped_output, error
