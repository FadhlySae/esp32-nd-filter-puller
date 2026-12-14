"""
Pipeline Visi Real-Time OpenCV -> Closed-Loop PID -> ESP32 (Pekan 1).

Fitur:
- Mengunci Auto-Exposure & Auto White Balance kamera (dengan peringatan bila driver menolak)
- Mengukur luminance rata-rata pada ROI tengah (Rec. 709)
- Menjalankan PID controller pada 5–10 Hz
- Mengirim target sudut cincin ND ke ESP32 via HTTP POST /api/target (atau mode --dry-run)
- Overlay HUD untuk debugging dan verifikasi manual exposure lock
"""

import argparse
import time

import cv2
import numpy as np
import requests

from config import CommsConfig, PIDConfig, VisionConfig
from pid import NDPIDController


def configure_camera(cap: cv2.VideoCapture, vcfg: VisionConfig) -> None:
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, vcfg.frame_width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, vcfg.frame_height)

    if vcfg.lock_exposure:
        # DirectShow (Windows): 0.25 = manual mode; V4L2 (Linux): 1 = manual mode
        ok_ae = cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
        ok_exp = cap.set(cv2.CAP_PROP_EXPOSURE, vcfg.manual_exposure)
        if not (ok_ae and ok_exp):
            print(
                "[WARN] Driver kamera mungkin tidak mendukung penguncian exposure via OpenCV. "
                "Verifikasi manual dengan menutup lensa sebagian!"
            )

    if vcfg.lock_white_balance:
        cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        cap.set(cv2.CAP_PROP_WB_TEMPERATURE, vcfg.manual_wb_temperature)


def compute_roi_luminance(frame: np.ndarray, vcfg: VisionConfig) -> tuple[float, tuple[int, int, int, int]]:
    h, w = frame.shape[:2]
    rw = int(w * vcfg.roi_width_frac)
    rh = int(h * vcfg.roi_height_frac)
    x1 = (w - rw) // 2
    y1 = (h - rh) // 2
    x2 = x1 + rw
    y2 = y1 + rh

    roi = frame[y1:y2, x1:x2]
    # Luminance Rec. 709 dari BGR
    lum_map = 0.0722 * roi[:, :, 0] + 0.7152 * roi[:, :, 1] + 0.2126 * roi[:, :, 2]
    return float(np.mean(lum_map)), (x1, y1, x2, y2)


def send_target_to_esp32(
    session: requests.Session,
    base_url: str,
    timeout: float,
    angle_deg: float,
    target_lum: float,
    measured_lum: float,
) -> bool:
    payload = {
        "angle_deg": round(angle_deg, 2),
        "target_luminance": round(target_lum, 2),
        "measured_luminance": round(measured_lum, 2),
    }
    try:
        resp = session.post(f"{base_url}/api/target", json=payload, timeout=timeout)
        return resp.status_code == 200
    except requests.RequestException:
        return False


def main() -> None:
    parser = argparse.ArgumentParser(description="Pipeline OpenCV + PID untuk Filter ND")
    parser.add_argument("--camera", type=int, default=0, help="Index kamera OpenCV")
    parser.add_argument("--esp32-url", type=str, default=CommsConfig.esp32_base_url)
    parser.add_argument("--target", type=float, default=PIDConfig.target_luminance)
    parser.add_argument("--rate", type=float, default=PIDConfig.loop_hz)
    parser.add_argument("--dry-run", action="store_true", help="Jalankan tanpa mengirim ke ESP32")
    args = parser.parse_args()

    vcfg = VisionConfig(camera_index=args.camera)
    pcfg = PIDConfig(target_luminance=args.target, loop_hz=args.rate)
    ccfg = CommsConfig(esp32_base_url=args.esp32_url)

    cap = cv2.VideoCapture(vcfg.camera_index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(vcfg.camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"Gagal membuka kamera index {vcfg.camera_index}")

    configure_camera(cap, vcfg)

    pid = NDPIDController(
        kp=pcfg.kp,
        ki=pcfg.ki,
        kd=pcfg.kd,
        min_angle_deg=pcfg.min_angle_deg,
        max_angle_deg=pcfg.max_angle_deg,
        deadband_lum=pcfg.deadband_lum,
        max_step_deg=pcfg.max_step_deg,
    )

    session = requests.Session()
    loop_period = 1.0 / pcfg.loop_hz
    last_tick = time.perf_counter()

    target_angle = 0.0
    last_err = 0.0
    tx_ok = False
    target_lum = pcfg.target_luminance

    print("Tekan 'q' untuk keluar, '+' / '-' untuk mengubah target luminance, 'r' untuk reset PID.")

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("[ERROR] Gagal membaca frame dari kamera.")
                break

            measured_lum, (x1, y1, x2, y2) = compute_roi_luminance(frame, vcfg)

            now = time.perf_counter()
            dt = now - last_tick
            if dt >= loop_period:
                last_tick = now
                target_angle, last_err = pid.update(target_lum, measured_lum, dt)
                if not args.dry_run:
                    tx_ok = send_target_to_esp32(
                        session,
                        ccfg.esp32_base_url,
                        ccfg.http_timeout_sec,
                        target_angle,
                        target_lum,
                        measured_lum,
                    )

            # Gambar ROI & HUD
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            status_tx = "DRY-RUN" if args.dry_run else ("ESP32 OK" if tx_ok else "ESP32 ERR")
            lines = [
                f"Lum: {measured_lum:6.1f} / Target: {target_lum:5.1f} (Err: {last_err:+6.1f})",
                f"PID Angle: {target_angle:5.1f} deg | Loop: {pcfg.loop_hz:.1f} Hz | {status_tx}",
            ]
            for idx, text in enumerate(lines):
                cv2.putText(
                    frame,
                    text,
                    (12, 28 + idx * 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.62,
                    (0, 255, 255),
                    2,
                )

            cv2.imshow("ND Filter Closed-Loop Vision (EL3012)", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key in (ord("+"), ord("=")):
                target_lum = min(240.0, target_lum + 5.0)
            elif key == ord("-"):
                target_lum = max(15.0, target_lum - 5.0)
            elif key == ord("r"):
                pid.reset(0.0)
                target_angle = 0.0
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
