"""
All-in-One IoT Dashboard Server (OpenCV + Closed-Loop PID + ESP32 ND Controller).

Fitur:
- Live MJPEG video stream dengan ROI box & luminance HUD
- Plug-and-play camera switcher (Sony a6400 via Imaging Edge Webcam / Capture Card / Webcam / Simulasi)
- Tetap online & responsif walaupun ESP32 belum terhubung (non-blocking HTTP bridge)
- Kontrol AUTO (PID) / MANUAL, slider sudut ND, Home ND, STOP
- Live PID tuning (Target Luminance, Kp, Ki, Kd, Deadband, Loop Hz)
- History telemetri real-time untuk grafik di browser PC maupun HP

Jalankan:
    python vision/dashboard_server.py
Lalu buka http://localhost:8000 (atau http://<IP-LAPTOP>:8000 dari HP).
"""

import argparse
import math
import socket
import threading
import time
from collections import deque

import cv2
import numpy as np
import requests
from flask import Flask, Response, jsonify, render_template, request

from config import CommsConfig, PIDConfig, VisionConfig
from pid import NDPIDController


def get_local_ips() -> list[str]:
    ips: list[str] = []
    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    return ips


class DashboardController:
    def __init__(self, initial_camera: str = "0", esp32_url: str = CommsConfig.esp32_base_url) -> None:
        self.vcfg = VisionConfig()
        self.pcfg = PIDConfig()

        self.lock = threading.Lock()
        self.running = True

        # Camera state
        self.camera_source: str = initial_camera  # "0", "1", ..., atau "sim"
        self.camera_status: str = "Initializing"
        self.cap: cv2.VideoCapture | None = None
        self.latest_jpeg: bytes = self._encode_placeholder("Starting camera...")
        self.measured_luminance: float = 0.0
        self.sim_ambient_lum: float = 520.0

        # Control & PID state
        self.mode: str = "MANUAL"  # "MANUAL" atau "AUTO"
        self.target_luminance: float = self.pcfg.target_luminance
        self.loop_hz: float = self.pcfg.loop_hz
        self.cmd_angle_deg: float = 0.0
        self.manual_angle_deg: float = 0.0
        self.last_error_lum: float = 0.0

        self.pid = NDPIDController(
            kp=self.pcfg.kp,
            ki=self.pcfg.ki,
            kd=self.pcfg.kd,
            min_angle_deg=self.pcfg.min_angle_deg,
            max_angle_deg=self.pcfg.max_angle_deg,
            deadband_lum=self.pcfg.deadband_lum,
            max_step_deg=self.pcfg.max_step_deg_per_tick,
            initial_angle_deg=0.0,
        )

        # ESP32 bridge state (non-blocking, boleh offline)
        self.esp32_url: str = esp32_url.rstrip("/")
        self.esp32_enabled: bool = True
        self.esp32_connected: bool = False
        self.esp32_status: dict = {
            "mode": "MANUAL",
            "current_angle_deg": 0.0,
            "target_angle_deg": 0.0,
            "current_steps": 0,
            "as5600_motor_deg": 0.0,
            "as5600_connected": False,
            "is_moving": False,
            "is_homing": False,
        }
        self._esp_session = requests.Session()
        self._pending_cmd_angle: float | None = None
        self._pending_esp_action: str | None = None  # "home" | "stop" | "mode_auto" | "mode_manual"

        # Rolling history untuk grafik real-time (maks 240 titik)
        self.start_time = time.monotonic()
        self.history: deque[dict] = deque(maxlen=240)

        # Mulai worker threads
        self._cam_thread = threading.Thread(target=self._camera_loop, daemon=True)
        self._ctrl_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._esp_thread = threading.Thread(target=self._esp32_loop, daemon=True)

        self._cam_thread.start()
        self._ctrl_thread.start()
        self._esp_thread.start()

    @staticmethod
    def _encode_placeholder(message: str) -> bytes:
        img = np.zeros((360, 640, 3), dtype=np.uint8)
        img[:] = (12, 12, 14)
        cv2.rectangle(img, (24, 24), (616, 336), (42, 42, 46), 1)
        cv2.putText(img, message, (44, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (160, 160, 155), 1, cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        return buf.tobytes() if ok else b""

    def _open_capture(self, source: str) -> cv2.VideoCapture | None:
        if source == "sim":
            return None
        try:
            idx = int(source)
        except ValueError:
            return None

        cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(idx)
        if not cap.isOpened():
            cap.release()
            return None

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.vcfg.frame_width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.vcfg.frame_height)
        return cap

    def scan_cameras(self) -> list[dict]:
        """Memindai index kamera 0..3 tanpa mengganggu kamera yang sedang aktif."""
        with self.lock:
            active_src = self.camera_source

        devices = [{"id": "sim", "label": "Simulated ND Camera (Offline Test)"}]
        for idx in range(4):
            sid = str(idx)
            if sid == active_src:
                devices.append({"id": sid, "label": f"Camera {idx} (Active)"})
                continue
            cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
            if cap.isOpened():
                ret, _ = cap.read()
                if ret:
                    devices.append({"id": sid, "label": f"Camera {idx} (Webcam / a6400)"})
            cap.release()
        return devices

    def set_camera_source(self, source: str) -> None:
        with self.lock:
            self.camera_source = str(source)
            self.camera_status = f"Switching to {source}..."

    def _generate_sim_frame(self) -> np.ndarray:
        """Menghasilkan frame simulasi yang bereaksi terhadap sudut ND secara real-time."""
        with self.lock:
            angle = self.esp32_status["current_angle_deg"] if self.esp32_connected else self.cmd_angle_deg
            ambient = self.sim_ambient_lum

        t_min, t_max = 1.0 / 32.0, 1.0 / 2.0
        clamped = max(0.0, min(90.0, angle))
        trans = t_min + (t_max - t_min) * (math.cos(math.radians(clamped)) ** 2)
        base_val = max(0.0, min(255.0, ambient * trans))

        # Buat frame dengan gradien vignetting tipis & grain halus seperti sensor kamera
        h, w = 480, 640
        noise = np.random.normal(0.0, 1.8, (h, w, 1)).astype(np.float32)
        frame = np.clip(base_val + noise, 0, 255).astype(np.uint8)
        frame = np.repeat(frame, 3, axis=2)

        cv2.putText(
            frame,
            f"SIM PLANT  AMB {ambient:.0f}  ND {clamped:.1f} DEG",
            (14, h - 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (200, 200, 195),
            1,
            cv2.LINE_AA,
        )
        return frame

    def _camera_loop(self) -> None:
        current_open_source: str | None = None
        while self.running:
            with self.lock:
                desired_source = self.camera_source

            if desired_source != current_open_source:
                if self.cap is not None:
                    self.cap.release()
                    self.cap = None
                current_open_source = desired_source
                if desired_source == "sim":
                    with self.lock:
                        self.camera_status = "Simulated ND Camera"
                else:
                    self.cap = self._open_capture(desired_source)
                    with self.lock:
                        if self.cap is not None:
                            self.camera_status = f"Connected (Camera {desired_source})"
                        else:
                            self.camera_status = f"Camera {desired_source} not found — using fallback"

            if current_open_source == "sim":
                frame = self._generate_sim_frame()
                ret = True
            elif self.cap is not None:
                ret, frame = self.cap.read()
                if not ret:
                    time.sleep(0.1)
                    continue
            else:
                with self.lock:
                    self.latest_jpeg = self._encode_placeholder(
                        f"Camera {current_open_source} unavailable. Pick another source."
                    )
                time.sleep(0.3)
                continue

            # Hitung luminance ROI (Rec. 709)
            h, w = frame.shape[:2]
            rw = int(w * self.vcfg.roi_width_frac)
            rh = int(h * self.vcfg.roi_height_frac)
            x1 = (w - rw) // 2
            y1 = (h - rh) // 2
            x2 = x1 + rw
            y2 = y1 + rh

            roi = frame[y1:y2, x1:x2]
            lum_map = 0.0722 * roi[:, :, 0] + 0.7152 * roi[:, :, 1] + 0.2126 * roi[:, :, 2]
            lum = float(np.mean(lum_map))

            with self.lock:
                self.measured_luminance = lum
                tgt_lum = self.target_luminance
                mode = self.mode
                cmd_ang = self.cmd_angle_deg
                err = self.last_error_lum
                esp_ok = self.esp32_connected

            # Gambar reticle ROI bergaya viewfinder optik (corner brackets + crosshair tipis)
            corner = max(14, min(rw, rh) // 7)
            col_roi = (34, 93, 232) if mode == "AUTO" else (210, 210, 206)  # BGR: Optical Amber / Chalk
            # 4 sudut ROI
            cv2.line(frame, (x1, y1), (x1 + corner, y1), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x1, y1), (x1, y1 + corner), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x2, y1), (x2 - corner, y1), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x2, y1), (x2, y1 + corner), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x1, y2), (x1 + corner, y2), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x1, y2), (x1, y2 - corner), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x2, y2), (x2 - corner, y2), col_roi, 2, cv2.LINE_AA)
            cv2.line(frame, (x2, y2), (x2, y2 - corner), col_roi, 2, cv2.LINE_AA)
            # Crosshair tengah tipis
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            cv2.line(frame, (cx - 8, cy), (cx + 8, cy), col_roi, 1, cv2.LINE_AA)
            cv2.line(frame, (cx, cy - 8), (cx, cy + 8), col_roi, 1, cv2.LINE_AA)

            # Bar HUD semi-transparan tipis di bagian atas viewfinder
            overlay = frame.copy()
            cv2.rectangle(overlay, (0, 0), (w, 34), (10, 10, 12), -1)
            cv2.addWeighted(overlay, 0.72, frame, 0.28, 0, frame)
            hud_left = f"ROI LUM {lum:5.1f}  |  TGT {tgt_lum:5.1f}  |  ERR {err:+5.1f}"
            hud_right = f"{mode}  ND {cmd_ang:4.1f} DEG"
            cv2.putText(frame, hud_left, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 236), 1, cv2.LINE_AA)
            cv2.putText(frame, hud_right, (w - 175, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col_roi, 1, cv2.LINE_AA)

            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 84])
            if ok:
                with self.lock:
                    self.latest_jpeg = buf.tobytes()

            time.sleep(0.03)  # ~30 FPS stream

    def _control_loop(self) -> None:
        last_tick = time.perf_counter()
        while self.running:
            with self.lock:
                hz = max(1.0, min(15.0, self.loop_hz))
            period = 1.0 / hz

            now = time.perf_counter()
            dt = now - last_tick
            if dt < period:
                time.sleep(min(0.02, period - dt))
                continue
            last_tick = now

            with self.lock:
                lum = self.measured_luminance
                tgt_lum = self.target_luminance
                mode = self.mode

                if mode == "AUTO":
                    angle_out, err_lum = self.pid.update(tgt_lum, lum, dt)
                    self.cmd_angle_deg = angle_out
                    self.last_error_lum = err_lum
                else:
                    self.cmd_angle_deg = self.manual_angle_deg
                    self.last_error_lum = tgt_lum - lum

                self._pending_cmd_angle = self.cmd_angle_deg
                actual_angle = (
                    self.esp32_status["current_angle_deg"]
                    if self.esp32_connected
                    else self.cmd_angle_deg
                )
                self.history.append(
                    {
                        "t": round(time.monotonic() - self.start_time, 2),
                        "target_lum": round(tgt_lum, 2),
                        "measured_lum": round(lum, 2),
                        "cmd_angle": round(self.cmd_angle_deg, 2),
                        "actual_angle": round(actual_angle, 2),
                    }
                )

    def _esp32_loop(self) -> None:
        last_status_poll = 0.0
        last_sent_angle: float | None = None
        while self.running:
            with self.lock:
                enabled = self.esp32_enabled
                base_url = self.esp32_url
                action = self._pending_esp_action
                self._pending_esp_action = None
                cmd_angle = self._pending_cmd_angle
                tgt_lum = self.target_luminance
                meas_lum = self.measured_luminance
                mode = self.mode

            if not enabled or not base_url:
                with self.lock:
                    self.esp32_connected = False
                time.sleep(0.3)
                continue

            # 1. Kirim aksi prioritas (Home / Stop / Mode)
            if action is not None:
                try:
                    if action == "home":
                        self._esp_session.post(f"{base_url}/api/home", json={}, timeout=0.4)
                    elif action == "stop":
                        self._esp_session.post(f"{base_url}/api/stop", json={}, timeout=0.4)
                    elif action == "mode_auto":
                        self._esp_session.post(f"{base_url}/api/mode", json={"mode": "AUTO"}, timeout=0.4)
                    elif action == "mode_manual":
                        self._esp_session.post(f"{base_url}/api/mode", json={"mode": "MANUAL"}, timeout=0.4)
                    with self.lock:
                        self.esp32_connected = True
                except requests.RequestException:
                    with self.lock:
                        self.esp32_connected = False

            # 2. Kirim target sudut jika berubah atau sedang AUTO
            should_send = cmd_angle is not None and (
                mode == "AUTO" or last_sent_angle is None or abs(cmd_angle - last_sent_angle) >= 0.05
            )
            if should_send:
                try:
                    resp = self._esp_session.post(
                        f"{base_url}/api/target",
                        json={
                            "angle_deg": round(float(cmd_angle), 2),
                            "target_luminance": round(float(tgt_lum), 2),
                            "measured_luminance": round(float(meas_lum), 2),
                        },
                        timeout=0.35,
                    )
                    if resp.status_code == 200:
                        last_sent_angle = cmd_angle
                        with self.lock:
                            self.esp32_connected = True
                except requests.RequestException:
                    with self.lock:
                        self.esp32_connected = False

            # 3. Poll /api/status tiap ~0.5 detik
            now = time.monotonic()
            if now - last_status_poll >= 0.5:
                last_status_poll = now
                try:
                    resp = self._esp_session.get(f"{base_url}/api/status", timeout=0.35)
                    if resp.status_code == 200:
                        data = resp.json()
                        with self.lock:
                            self.esp32_connected = True
                            self.esp32_status.update(data)
                except requests.RequestException:
                    with self.lock:
                        self.esp32_connected = False

            time.sleep(0.08)

    def get_jpeg_frame(self) -> bytes:
        with self.lock:
            return self.latest_jpeg

    def get_state(self) -> dict:
        with self.lock:
            return {
                "camera_source": self.camera_source,
                "camera_status": self.camera_status,
                "sim_ambient_lum": self.sim_ambient_lum,
                "mode": self.mode,
                "measured_luminance": round(self.measured_luminance, 2),
                "target_luminance": round(self.target_luminance, 2),
                "error_luminance": round(self.last_error_lum, 2),
                "cmd_angle_deg": round(self.cmd_angle_deg, 2),
                "manual_angle_deg": round(self.manual_angle_deg, 2),
                "pid": {
                    "kp": self.pid.kp,
                    "ki": self.pid.ki,
                    "kd": self.pid.kd,
                    "deadband_lum": self.pid.deadband_lum,
                    "loop_hz": self.loop_hz,
                },
                "esp32": {
                    "url": self.esp32_url,
                    "enabled": self.esp32_enabled,
                    "connected": self.esp32_connected,
                    "status": dict(self.esp32_status),
                },
                "history": list(self.history)[-120:],
            }

    def set_mode(self, mode: str) -> None:
        m = mode.upper()
        if m not in ("AUTO", "MANUAL"):
            return
        with self.lock:
            self.mode = m
            if m == "AUTO":
                self.pid.reset(self.cmd_angle_deg)
                self._pending_esp_action = "mode_auto"
            else:
                self.manual_angle_deg = self.cmd_angle_deg
                self._pending_esp_action = "mode_manual"

    def set_manual_angle(self, angle_deg: float) -> None:
        clamped = max(0.0, min(90.0, float(angle_deg)))
        with self.lock:
            self.manual_angle_deg = clamped
            if self.mode == "MANUAL":
                self.cmd_angle_deg = clamped
                self._pending_cmd_angle = clamped

    def update_pid(self, data: dict) -> None:
        with self.lock:
            if "target_luminance" in data:
                self.target_luminance = max(10.0, min(245.0, float(data["target_luminance"])))
            if "kp" in data:
                self.pid.kp = max(0.0, float(data["kp"]))
            if "ki" in data:
                self.pid.ki = max(0.0, float(data["ki"]))
            if "kd" in data:
                self.pid.kd = max(0.0, float(data["kd"]))
            if "deadband_lum" in data:
                self.pid.deadband_lum = max(0.0, float(data["deadband_lum"]))
            if "loop_hz" in data:
                self.loop_hz = max(1.0, min(15.0, float(data["loop_hz"])))
            if "sim_ambient_lum" in data:
                self.sim_ambient_lum = max(50.0, min(2000.0, float(data["sim_ambient_lum"])))
            if data.get("reset"):
                self.pid.reset(0.0)
                self.cmd_angle_deg = 0.0
                self.manual_angle_deg = 0.0

    def update_esp32_config(self, url: str | None, enabled: bool | None) -> None:
        with self.lock:
            if url is not None:
                self.esp32_url = url.strip().rstrip("/")
            if enabled is not None:
                self.esp32_enabled = bool(enabled)

    def trigger_home(self) -> None:
        with self.lock:
            self.mode = "MANUAL"
            self.manual_angle_deg = 0.0
            self.cmd_angle_deg = 0.0
            self.pid.reset(0.0)
            self._pending_esp_action = "home"

    def trigger_stop(self) -> None:
        with self.lock:
            self.mode = "MANUAL"
            self.manual_angle_deg = self.esp32_status["current_angle_deg"] if self.esp32_connected else self.cmd_angle_deg
            self.cmd_angle_deg = self.manual_angle_deg
            self._pending_esp_action = "stop"


app = Flask(__name__)
controller: DashboardController | None = None


@app.route("/")
def index():
    return render_template("dashboard.html")


@app.route("/video_feed")
def video_feed():
    def generate():
        while True:
            frame = controller.get_jpeg_frame()
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
            time.sleep(0.04)

    return Response(generate(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/state", methods=["GET"])
def api_state():
    return jsonify(controller.get_state())


@app.route("/api/cameras", methods=["GET"])
def api_cameras():
    return jsonify({"cameras": controller.scan_cameras()})


@app.route("/api/camera", methods=["POST"])
def api_camera():
    data = request.get_json(silent=True) or {}
    source = str(data.get("source", "0"))
    controller.set_camera_source(source)
    return jsonify({"ok": True, "source": source})


@app.route("/api/mode", methods=["POST"])
def api_mode():
    data = request.get_json(silent=True) or {}
    controller.set_mode(str(data.get("mode", "MANUAL")))
    return jsonify({"ok": True})


@app.route("/api/target", methods=["POST"])
def api_target():
    data = request.get_json(silent=True) or {}
    if "angle_deg" in data:
        controller.set_manual_angle(float(data["angle_deg"]))
    return jsonify({"ok": True})


@app.route("/api/pid", methods=["POST"])
def api_pid():
    data = request.get_json(silent=True) or {}
    controller.update_pid(data)
    return jsonify({"ok": True})


@app.route("/api/esp32/config", methods=["POST"])
def api_esp32_config():
    data = request.get_json(silent=True) or {}
    controller.update_esp32_config(data.get("url"), data.get("enabled"))
    return jsonify({"ok": True})


@app.route("/api/esp32/home", methods=["POST"])
def api_esp32_home():
    controller.trigger_home()
    return jsonify({"ok": True})


@app.route("/api/esp32/stop", methods=["POST"])
def api_esp32_stop():
    controller.trigger_stop()
    return jsonify({"ok": True})


def main() -> None:
    global controller
    parser = argparse.ArgumentParser(description="All-in-One IoT Dashboard (OpenCV + PID + ESP32)")
    parser.add_argument("--host", type=str, default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--camera", type=str, default="0", help="Index kamera awal (0, 1, ...) atau 'sim'")
    parser.add_argument("--esp32-url", type=str, default=CommsConfig.esp32_base_url)
    args = parser.parse_args()

    controller = DashboardController(initial_camera=args.camera, esp32_url=args.esp32_url)

    print("\n=== ND Filter IoT Dashboard Server ===")
    print(f"Laptop : http://localhost:{args.port}")
    for ip in get_local_ips():
        print(f"Phone  : http://{ip}:{args.port}")
    print(f"ESP32  : {args.esp32_url} (tetap bisa dipakai meski ESP32 offline)\n")

    app.run(host=args.host, port=args.port, debug=False, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
