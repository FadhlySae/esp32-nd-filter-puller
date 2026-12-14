"""Konfigurasi terpusat untuk pipeline visi OpenCV dan kontroler PID."""

from dataclasses import dataclass


@dataclass
class VisionConfig:
    camera_index: int = 0
    frame_width: int = 640
    frame_height: int = 480

    # Penguncian manual kamera (WAJIB untuk closed-loop ND)
    # Catatan: nilai manual_exposure sangat bergantung pada driver OS (Windows DirectShow biasanya -1 s/d -13)
    lock_exposure: bool = True
    manual_exposure: float = -6.0
    lock_white_balance: bool = True
    manual_wb_temperature: float = 4600.0

    # ROI proporsional di tengah frame (fraksi 0.0..1.0)
    roi_width_frac: float = 0.4
    roi_height_frac: float = 0.4


@dataclass
class PIDConfig:
    # Gain konservatif (dominan P/PI) untuk loop 5-10 Hz
    kp: float = 0.22
    ki: float = 0.08
    kd: float = 0.0

    loop_hz: float = 5.0
    target_luminance: float = 128.0  # Skala 0..255
    deadband_lum: float = 3.0        # Meredam hunting akibat backlash & noise

    min_angle_deg: float = 0.0       # ND2
    max_angle_deg: float = 90.0      # ND32
    max_step_deg_per_tick: float = 5.0  # Slew-rate limiter per siklus loop


@dataclass
class CommsConfig:
    esp32_base_url: str = "http://192.168.4.1"
    http_timeout_sec: float = 0.35
