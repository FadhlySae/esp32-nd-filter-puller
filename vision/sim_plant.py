"""
Simulasi Plant Filter Variable ND (ND2–ND32) + Closed-Loop PID (Pekan 1).

Memodelkan:
- Transmisi optik Variable ND2 (T=0.50 pada 0 deg) s/d ND32 (T=0.03125 pada 90 deg)
- Kecepatan maksimum stepper 28BYJ-48 melalui rasio GT2 (~8 deg/s)
- Backlash mekanis (hysteresis arah balik)
- Latensi loop 5-10 Hz (1 siklus transport delay) dan noise pengukuran kamera
"""

import argparse
import csv
import math
from collections import deque
from pathlib import Path

import numpy as np

from pid import NDPIDController


class NDOpticalPlant:
    def __init__(
        self,
        max_speed_deg_s: float = 8.0,
        backlash_deg: float = 1.2,
        noise_std_lum: float = 1.0,
        delay_ticks: int = 1,
        seed: int = 42,
    ) -> None:
        self.max_speed_deg_s = max_speed_deg_s
        self.backlash_deg = backlash_deg
        self.noise_std_lum = noise_std_lum
        self.rng = np.random.default_rng(seed)

        self.motor_angle_deg = 0.0
        self.ring_angle_deg = 0.0
        self.cmd_queue: deque[float] = deque([0.0] * max(0, delay_ticks))

    @staticmethod
    def nd_transmission(angle_deg: float) -> float:
        """
        Model transmisi optik Variable ND2–ND32 (0..90 deg):
        T(0 deg)  = 1/2  = 0.50000 (ND2)
        T(90 deg) = 1/32 = 0.03125 (ND32)
        Menggunakan kurva cos^2(theta) yang diskalakan agar halus & realistis.
        """
        clamped = max(0.0, min(90.0, angle_deg))
        t_min = 1.0 / 32.0
        t_max = 1.0 / 2.0
        cos_sq = math.cos(math.radians(clamped)) ** 2
        return t_min + (t_max - t_min) * cos_sq

    def step(self, cmd_angle_deg: float, ambient_lum: float, dt: float) -> tuple[float, float]:
        """Advance plant by dt seconds. Returns (measured_luminance, actual_ring_angle_deg)."""
        # Transport delay (kamera + WiFi)
        self.cmd_queue.append(cmd_angle_deg)
        active_cmd = self.cmd_queue.popleft()

        # Batas kecepatan motor stepper
        max_delta = self.max_speed_deg_s * dt
        delta = max(-max_delta, min(max_delta, active_cmd - self.motor_angle_deg))
        self.motor_angle_deg = max(0.0, min(90.0, self.motor_angle_deg + delta))

        # Model backlash sederhana (play zone ±backlash/2)
        half_bl = self.backlash_deg * 0.5
        if self.motor_angle_deg - self.ring_angle_deg > half_bl:
            self.ring_angle_deg = self.motor_angle_deg - half_bl
        elif self.motor_angle_deg - self.ring_angle_deg < -half_bl:
            self.ring_angle_deg = self.motor_angle_deg + half_bl

        # Luminance terukur (clamp 0..255 + noise sensor)
        transmission = self.nd_transmission(self.ring_angle_deg)
        raw_lum = ambient_lum * transmission
        noisy_lum = raw_lum + float(self.rng.normal(0.0, self.noise_std_lum))
        measured_lum = max(0.0, min(255.0, noisy_lum))
        return measured_lum, self.ring_angle_deg


def run_simulation(
    kp: float,
    ki: float,
    kd: float,
    rate_hz: float,
    duration_s: float,
    target_lum: float,
    save_csv: str | None = None,
    show_plot: bool = False,
) -> None:
    dt = 1.0 / rate_hz
    steps = int(duration_s * rate_hz)

    plant = NDOpticalPlant(max_speed_deg_s=8.0, backlash_deg=1.2, noise_std_lum=1.0, delay_ticks=1)
    pid = NDPIDController(
        kp=kp,
        ki=ki,
        kd=kd,
        deadband_lum=3.0,
        max_step_deg=5.0,
        initial_angle_deg=0.0,
    )

    records = []
    cmd_angle = 0.0

    for i in range(steps):
        t = i * dt
        # Skenario gangguan cahaya ambien:
        # 0..10s: terang sedang (500 -> ND2=250, butuh ND sedang)
        # 10..20s: lonjakan cahaya matahari (1200 -> butuh ND lebih gelap)
        # 20..30s: awan lewat / lebih redup (350 -> butuh ND lebih terang)
        if t < 10.0:
            ambient_lum = 500.0
        elif t < 20.0:
            ambient_lum = 1200.0
        else:
            ambient_lum = 350.0

        measured_lum, ring_angle = plant.step(cmd_angle, ambient_lum, dt)
        cmd_angle, err_lum = pid.update(target_lum, measured_lum, dt)

        records.append((t, ambient_lum, target_lum, measured_lum, err_lum, cmd_angle, ring_angle))

    # Hitung metrik ringkas pada segmen akhir tiap step (steady-state error)
    seg1_err = np.mean([abs(r[4]) for r in records if 7.0 <= r[0] < 10.0])
    seg2_err = np.mean([abs(r[4]) for r in records if 17.0 <= r[0] < 20.0])
    seg3_err = np.mean([abs(r[4]) for r in records if 27.0 <= r[0] <= 30.0])

    print("=== Hasil Simulasi Closed-Loop PID Filter ND ===")
    print(f"Gain PID   : Kp={kp}, Ki={ki}, Kd={kd} | Rate={rate_hz:.1f} Hz | Target Lum={target_lum}")
    print(f"MAE 7-10s  : {seg1_err:.2f} (ambient=500)")
    print(f"MAE 17-20s : {seg2_err:.2f} (ambient=1200)")
    print(f"MAE 27-30s : {seg3_err:.2f} (ambient=350)")

    if save_csv:
        out_path = Path(save_csv)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["time_s", "ambient_lum", "target_lum", "measured_lum", "error_lum", "cmd_angle_deg", "ring_angle_deg"]
            )
            writer.writerows(records)
        print(f"Log CSV disimpan ke: {out_path}")

    if show_plot:
        import matplotlib.pyplot as plt

        t_arr = [r[0] for r in records]
        lum_arr = [r[3] for r in records]
        tgt_arr = [r[2] for r in records]
        cmd_arr = [r[5] for r in records]
        ang_arr = [r[6] for r in records]

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        ax1.plot(t_arr, lum_arr, label="Measured Luminance")
        ax1.plot(t_arr, tgt_arr, "--", label="Target Luminance")
        ax1.set_ylabel("Luminance (0-255)")
        ax1.set_title(f"Simulasi PID Filter ND (Kp={kp}, Ki={ki}, Kd={kd}, {rate_hz} Hz)")
        ax1.grid(True)
        ax1.legend()

        ax2.plot(t_arr, cmd_arr, "--", label="PID Target Angle (deg)")
        ax2.plot(t_arr, ang_arr, label="Actual Ring Angle (deg)")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("ND Ring Angle (deg)")
        ax2.set_ylim(-5, 95)
        ax2.grid(True)
        ax2.legend()

        plt.tight_layout()
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description="Simulasi Plant ND + Closed-Loop PID")
    parser.add_argument("--kp", type=float, default=0.22)
    parser.add_argument("--ki", type=float, default=0.08)
    parser.add_argument("--kd", type=float, default=0.0)
    parser.add_argument("--rate", type=float, default=5.0, help="Frekuensi loop (Hz), 5-10 Hz")
    parser.add_argument("--duration", type=float, default=30.0, help="Durasi simulasi (detik)")
    parser.add_argument("--target", type=float, default=128.0, help="Target luminance (0-255)")
    parser.add_argument("--csv", type=str, default=None, help="Path output CSV (opsional)")
    parser.add_argument("--plot", action="store_true", help="Tampilkan grafik matplotlib")
    args = parser.parse_args()

    run_simulation(
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
        rate_hz=args.rate,
        duration_s=args.duration,
        target_lum=args.target,
        save_csv=args.csv,
        show_plot=args.plot,
    )


if __name__ == "__main__":
    main()
