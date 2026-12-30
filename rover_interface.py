"""
╔══════════════════════════════════════════════════════════════════════╗
║          SMART ROBOT CAR — CONTRÔLEUR INTELLIGENT LOCAL              ║
║          Interface PyQt5 + OpenCV + YOLO + Serial (ESP32/Arduino)    ║
╚══════════════════════════════════════════════════════════════════════╝
"""

import sys
import os
import re
import math
import time
import threading
import traceback
from html import escape
from pathlib import Path
from queue import Queue, Empty, Full

if sys.version_info < (3, 11):
    raise RuntimeError(
        "Ce programme demande Python 3.11 ou plus recent. "
        f"Interpreteur actuel : {sys.executable} "
        f"(Python {sys.version_info.major}.{sys.version_info.minor})."
    )

# Sous Windows, PyTorch doit charger ses DLL avant PyQt5.
try:
    from ultralytics import YOLO
    YOLO_IMPORT_ERROR = None
except Exception as exc:
    YOLO = None
    YOLO_IMPORT_ERROR = exc

import cv2
import numpy as np
import serial
from serial.tools import list_ports
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QObject
from PyQt5.QtGui import QImage, QPixmap, QFont, QColor, QPalette
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QFrame, QSizePolicy, QProgressBar,
    QSlider, QSpinBox, QGroupBox, QGridLayout, QSpacerItem, QTextEdit
)

# ════════════════════════════════════════════════════════════
#  CONFIGURATION GLOBALE
# ════════════════════════════════════════════════════════════
# Laisser vide pour detecter automatiquement l'ESP32 USB.
# Pour forcer un port : set ROVER_SERIAL_PORT=COM12
SERIAL_PORT      = os.getenv("ROVER_SERIAL_PORT")
BAUDRATE         = 115200
CAMERA_INDEX     = 0
CAMERA_WIDTH     = 640
CAMERA_HEIGHT    = 480
APP_DIR = Path(__file__).resolve().parent
YOLO_MODEL_NAMES = ("yolov8s-worldv2-objets.pt", "yolov8n.pt")
YOLO_MODEL = next(
    (
        folder / model_name
        for folder in (APP_DIR, APP_DIR.parent, Path.cwd())
        for model_name in YOLO_MODEL_NAMES
        if (folder / model_name).is_file()
    ),
    APP_DIR / YOLO_MODEL_NAMES[0],
)
DETECTION_CLASSES = {
    0: "Téléphone",
    1: "Carte bancaire",
    2: "Cube",
    3: "Personne",
}
DETECTION_CONFIDENCE = 0.25
DETECTION_INTERVAL = 0.2
COMMAND_INTERVAL   = 0.20
TARGET_LOST_TIMEOUT = 0.5

# Calibration du suivi. Ajuster le FOV avec la fiche technique de la camera.
CAMERA_HORIZONTAL_FOV_DEG = 60.0
CENTER_ANGLE_DEG = 8.0
TARGET_DISTANCE_M = 0.90
DISTANCE_TOLERANCE_M = 0.08
MIN_SAFE_DISTANCE_M = 0.80
APPROACH_SLOWDOWN_DISTANCE_M = 0.50
VISUAL_STOP_AREA_RATIO = 0.45
VISUAL_STOP_HEIGHT_RATIO = 0.99

# Commandes normalisees envoyees pendant le suivi de cible.
DETECTION_TURN_OMEGA = 0.025
DETECTION_STEERING_FULL_ANGLE_DEG = 25.0
DETECTION_ANGLE_FILTER_ALPHA = 0.35
DETECTION_FORWARD_SPEED = 0.18
DETECTION_MIN_FORWARD_SPEED = 0.05
DETECTION_REVERSE_SPEED = 0.05

# Hauteur physique moyenne utilisee par le modele camera stenope.
OBJECT_HEIGHT_METERS = {
    "Personne": 1.70,
    "Telephone": 0.15,
    "Téléphone": 0.15,
    "Carte bancaire": 0.054,
    "Cube": 0.05,
}

TARGET_DISTANCE_METERS = {
    "Personne": 0.90,
    "Telephone": 0.80,
    "Téléphone": 1.50,
    "Carte bancaire": 0.70,
    "Cube": 0.70,
}

FORWARD_SPEED    = 60
TURN_SPEED       = 40

TELEMETRY_RE = re.compile(
    r"^\[TEL\]\s+SRC:(?P<src>\S+)\s+"
    r"vx:(?P<vx>[-+]?\d+(?:\.\d+)?)\s+"
    r"vy:(?P<vy>[-+]?\d+(?:\.\d+)?)\s+"
    r"w:(?P<w>[-+]?\d+(?:\.\d+)?)\s+"
    r"RPM:(?P<rpm>[-+0-9.,]+)"
)

DEFAULT_COLOR = (88, 166, 255)   # bleu
DEFAULT_HEX   = "#58a6ff"

CLASS_COLORS = {
    0: {"color": (86, 211, 100),  "hex": "#56d364"},
    1: {"color": (240, 136, 62),  "hex": "#f0883e"},
    2: {"color": (163, 113, 247), "hex": "#a371f7"},
    3: {"color": (88, 166, 255),  "hex": "#58a6ff"},
}


def find_rover_serial_port(preferred_port=None):
    if preferred_port:
        return preferred_port

    usb_ports = []
    for port in list_ports.comports():
        description = (port.description or "").lower()
        hwid = (port.hwid or "").lower()
        if "bluetooth" in description or "bthenum" in hwid:
            continue
        if port.vid is not None or "usb" in description or "usb" in hwid:
            usb_ports.append(port)

    if not usb_ports:
        return None

    preferred_names = ("cp210", "ch340", "ch910", "esp32", "silicon labs")
    usb_ports.sort(
        key=lambda port: not any(
            name in (port.description or "").lower()
            for name in preferred_names
        )
    )
    return usb_ports[0].device


# ════════════════════════════════════════════════════════════
#  ÉTATS DU ROBOT
# ════════════════════════════════════════════════════════════
class RobotState:
    STOPPED        = ("🛑 Robot arrêté",          "#f85149")
    FORWARD        = ("⬆️ Robot avance",           "#56d364")
    TURN_LEFT      = ("⬅️ Robot tourne à gauche",  "#58a6ff")
    TURN_RIGHT     = ("➡️ Robot tourne à droite",  "#f0883e")
    NO_DETECTION   = ("👁️ Aucune détection",        "#8b949e")
    AUTO_OFF       = ("⏸️ Mode manuel",             "#8b949e")
    CAMERA_OFF     = ("📷 Caméra inactive",         "#8b949e")


# ════════════════════════════════════════════════════════════
#  SIGNAL BRIDGE
# ════════════════════════════════════════════════════════════
class SignalBridge(QObject):
    frame_ready    = pyqtSignal(object, list)
    state_changed  = pyqtSignal(str, str)
    log_message    = pyqtSignal(str)
    serial_connection_result = pyqtSignal(bool, str)
    serial_data = pyqtSignal(str, str)


# ════════════════════════════════════════════════════════════
#  CONTRÔLEUR SÉRIE
# ════════════════════════════════════════════════════════════
class SerialController:
    def __init__(self, port: str, baudrate: int):
        self.preferred_port = port
        self.port = None
        self.baudrate = baudrate
        self.connection = None
        self.lock = threading.Lock()
        self.data_callback = None
        self.reader_thread = None
        self.reader_stop = threading.Event()

    def _notify_data(self, direction, message):
        if self.data_callback:
            self.data_callback(direction, message)

    def _start_reader(self):
        connection = self.connection
        self.reader_stop.clear()

        def reader():
            while not self.reader_stop.is_set() and connection.is_open:
                try:
                    line = connection.readline().decode(
                        errors="replace"
                    ).strip()
                    if line:
                        self._notify_data("RX", line)
                except (serial.SerialException, OSError) as exc:
                    if not self.reader_stop.is_set():
                        self._notify_data("ERR", str(exc))
                    break

        self.reader_thread = threading.Thread(target=reader, daemon=True)
        self.reader_thread.start()

    def connect(self):
        self.close()
        detected_port = find_rover_serial_port(self.preferred_port)
        if detected_port is None:
            print("Aucun port USB ESP32 detecte")
            self.connection = None
            self.port = None
            return False, "Aucun port USB ESP32 detecte"

        self.port = detected_port
        try:
            self.connection = serial.Serial(
                self.port, self.baudrate, timeout=0.1, write_timeout=1
            )
            # L'ouverture du port peut redemarrer l'ESP32.
            time.sleep(2)
            self.connection.reset_input_buffer()
            self.connection.write(b"ping\n")
            self._notify_data("TX", "ping")

            deadline = time.time() + 1.5
            while time.time() < deadline:
                response = self.connection.readline().decode(
                    errors="replace"
                ).strip()
                if response:
                    self._notify_data("RX", response)
                if response == "[PONG]":
                    self.connection.write(b"mode radio\n")
                    self._notify_data("TX", "mode radio")
                    print(f"ESP32 connecte : {self.port} @ {self.baudrate}")
                    self._start_reader()
                    return True, f"ESP32 connecte sur {self.port}"

            self.close()
            return False, f"Aucune reponse ESP32 sur {detected_port}"
        except serial.SerialException as e:
            print(f"Erreur port serie : {e}")
            self.connection = None
            return False, f"Connexion impossible : {e}"

    @property
    def connected(self) -> bool:
        return self.connection is not None and self.connection.is_open

    def send(self, command: str):
        if not self.connected:
            print(f"[NON CONNECTE] {command}")
            return False
        try:
            with self.lock:
                self.connection.write(f"{command}\n".encode())
            self._notify_data("TX", command)
            print(f"📤 {command}")
            return True
        except Exception as e:
            print(f"❌ Erreur envoi série : {e}")
            self.close()
            return False

    def forward(self, speed=FORWARD_SPEED):
        self.send(f"v 0 {speed} 0")

    def turn_left(self, speed=TURN_SPEED):
        self.send(f"v 0 0 {speed}")

    def turn_right(self, speed=TURN_SPEED):
        self.send(f"v 0 0 {-speed}")

    def drive(self, vx=0, vy=0, omega=0):
        self.send(f"v {vx:.1f} {vy:.1f} {omega:.1f}")

    def stop(self):
        self.send("v 0 0 0")

    def close(self):
        self.reader_stop.set()
        connection = self.connection
        self.connection = None
        if connection is not None and connection.is_open:
            connection.close()
        if (self.reader_thread is not None
                and self.reader_thread is not threading.current_thread()):
            self.reader_thread.join(timeout=0.3)
        self.reader_thread = None


# ════════════════════════════════════════════════════════════
#  MOTEUR DE DÉCISION
# ════════════════════════════════════════════════════════════
class DecisionEngine:
    def __init__(self, serial: SerialController, bridge: SignalBridge):
        self.serial = serial
        self.bridge = bridge
        self.last_command_time = 0
        self.last_target_time = 0
        self.auto_mode = False
        self.max_forward_speed = FORWARD_SPEED
        self.max_turn_speed = TURN_SPEED
        self.filtered_angle_deg = None

    def send_detection_command(self, command, forward_speed=None, omega=0.0):
        commands = {
            "LEFT": f"v 0 0 {DETECTION_TURN_OMEGA}",
            "RIGHT": f"v 0 0 {-DETECTION_TURN_OMEGA}",
            "BACKWARD": f"v 0 {-DETECTION_REVERSE_SPEED:.3f} 0",
            "STOP": "v 0 0 0",
        }
        if command == "FORWARD":
            speed = (
                DETECTION_FORWARD_SPEED
                if forward_speed is None
                else self._clamp(
                    forward_speed,
                    DETECTION_MIN_FORWARD_SPEED,
                    DETECTION_FORWARD_SPEED,
                )
            )
            serial_command = f"v 0 {speed:.3f} 0"
        elif command == "DRIVE":
            speed = (
                DETECTION_FORWARD_SPEED
                if forward_speed is None
                else self._clamp(
                    forward_speed,
                    DETECTION_MIN_FORWARD_SPEED,
                    DETECTION_FORWARD_SPEED,
                )
            )
            omega = self._clamp(
                omega, -DETECTION_TURN_OMEGA, DETECTION_TURN_OMEGA
            )
            if abs(omega) < 0.001:
                omega = 0.0
            serial_command = f"v 0 {speed:.3f} {omega:.3f}"
        else:
            serial_command = commands.get(command)
        if serial_command is not None:
            self.serial.send(serial_command)

    @staticmethod
    def _clamp(value, minimum, maximum):
        return max(minimum, min(maximum, value))

    @staticmethod
    def _target_geometry(target, frame_width, frame_height):
        x1, y1, x2, y2 = target["box"]
        box_height = max(1, y2 - y1)
        x_center = (x1 + x2) / 2.0

        focal_px = frame_width / (
            2.0 * math.tan(math.radians(CAMERA_HORIZONTAL_FOV_DEG) / 2.0)
        )
        angle_deg = math.degrees(
            math.atan2(x_center - frame_width / 2.0, focal_px)
        )

        object_height = OBJECT_HEIGHT_METERS.get(target["label"])
        distance_m = None
        if object_height is not None:
            vertical_fov_rad = 2.0 * math.atan(
                math.tan(math.radians(CAMERA_HORIZONTAL_FOV_DEG) / 2.0)
                * frame_height / frame_width
            )
            focal_y_px = frame_height / (2.0 * math.tan(vertical_fov_rad / 2.0))
            distance_m = object_height * focal_y_px / box_height

        return angle_deg, distance_m

    @staticmethod
    def _target_screen_occupancy(target, frame_width, frame_height):
        x1, y1, x2, y2 = target["box"]
        left = max(0, min(frame_width, x1))
        right = max(0, min(frame_width, x2))
        top = max(0, min(frame_height, y1))
        bottom = max(0, min(frame_height, y2))
        box_width = max(0, right - left)
        box_height = max(0, bottom - top)
        area_ratio = (box_width * box_height) / max(1, frame_width * frame_height)
        height_ratio = box_height / max(1, frame_height)
        return area_ratio, height_ratio

    def _smooth_angle(self, angle_deg):
        if self.filtered_angle_deg is None:
            self.filtered_angle_deg = angle_deg
        else:
            alpha = DETECTION_ANGLE_FILTER_ALPHA
            self.filtered_angle_deg = (
                alpha * angle_deg + (1.0 - alpha) * self.filtered_angle_deg
            )
        return self.filtered_angle_deg

    def _steering_omega(self, angle_deg):
        if abs(angle_deg) <= CENTER_ANGLE_DEG:
            return 0.0, 0.0

        denominator = max(
            0.001, DETECTION_STEERING_FULL_ANGLE_DEG - CENTER_ANGLE_DEG
        )
        turn_ratio = self._clamp(
            (abs(angle_deg) - CENTER_ANGLE_DEG) / denominator,
            0.0,
            1.0,
        )
        omega = -math.copysign(DETECTION_TURN_OMEGA * turn_ratio, angle_deg)
        return omega, turn_ratio

    def process(self, detections: list, frame_width: int, frame_height: int):
        if not self.auto_mode:
            return

        now = time.time()
        if not detections:
            if (now - self.last_target_time >= TARGET_LOST_TIMEOUT
                    and now - self.last_command_time >= COMMAND_INTERVAL):
                self.filtered_angle_deg = None
                self.serial.stop()
                self.bridge.state_changed.emit(*RobotState.NO_DETECTION)
                self.last_command_time = now
            return

        self.last_target_time = now
        if now - self.last_command_time < COMMAND_INTERVAL:
            return

        target = max(
            detections,
            key=lambda d: ((d["box"][2] - d["box"][0])
                           * (d["box"][3] - d["box"][1]))
        )
        angle_deg, distance_m = self._target_geometry(
            target, frame_width, frame_height
        )
        area_ratio, height_ratio = self._target_screen_occupancy(
            target, frame_width, frame_height
        )
        angle_deg = self._smooth_angle(angle_deg)
        target["is_target"] = True
        target["angle_deg"] = angle_deg
        target["distance_m"] = distance_m
        target["area_ratio"] = area_ratio
        target["height_ratio"] = height_ratio

        distance_text = (
            f"{distance_m:.2f} m" if distance_m is not None else "inconnue"
        )

        target_distance = TARGET_DISTANCE_METERS.get(
            target["label"], TARGET_DISTANCE_M
        )
        target_distance = max(target_distance, MIN_SAFE_DISTANCE_M)
        approach_distance = target_distance + DISTANCE_TOLERANCE_M
        if distance_m is not None:
            target["target_distance_m"] = target_distance

        visual_stop = (
            area_ratio >= VISUAL_STOP_AREA_RATIO
            or height_ratio >= VISUAL_STOP_HEIGHT_RATIO
        )
        target["visual_safety_stop"] = visual_stop

        if visual_stop:
            self.send_detection_command("STOP")
            self.bridge.state_changed.emit(
                f"STOP securite visuelle - cible trop proche "
                f"({area_ratio * 100:.0f}% image, {height_ratio * 100:.0f}% hauteur)",
                target["hex"],
            )
        elif distance_m is not None and distance_m < target_distance:
            self.send_detection_command("BACKWARD")
            self.bridge.state_changed.emit(
                f"⬇ Sujet trop proche - recul lent - {distance_text} "
                f"(sécurité {target_distance:.2f} m)",
                target["hex"],
            )
        elif distance_m is not None and distance_m <= approach_distance:
            self.send_detection_command("STOP")
            self.bridge.state_changed.emit(
                f"🎯 Limite de distance atteinte - {distance_text} "
                f"(consigne {target_distance:.2f} m)",
                target["hex"],
            )
        elif distance_m is None:
            omega, _ = self._steering_omega(angle_deg)
            if omega != 0.0:
                self.serial.send(f"v 0 0 {omega:.3f}")
                direction = "gauche" if omega > 0 else "droite"
                message = (
                    f"↪ Correction {direction} {angle_deg:+.1f}° - distance inconnue"
                )
            else:
                self.send_detection_command("STOP")
                message = "🎯 Objet centre - distance non calibree"
            self.bridge.state_changed.emit(
                message, target["hex"]
            )
        else:
            distance_before_stop = distance_m - approach_distance
            slowdown_ratio = self._clamp(
                distance_before_stop / APPROACH_SLOWDOWN_DISTANCE_M,
                0.0,
                1.0,
            )
            forward_speed = (
                DETECTION_MIN_FORWARD_SPEED
                + (DETECTION_FORWARD_SPEED - DETECTION_MIN_FORWARD_SPEED)
                * slowdown_ratio
            )
            omega, turn_ratio = self._steering_omega(angle_deg)
            forward_speed *= 1.0 - 0.45 * turn_ratio
            self.send_detection_command("DRIVE", forward_speed, omega)

            if omega > 0:
                message = (
                    f"⬆ Avance + correction gauche {angle_deg:+.1f}° - "
                    f"{distance_text}"
                )
            elif omega < 0:
                message = (
                    f"⬆ Avance + correction droite {angle_deg:+.1f}° - "
                    f"{distance_text}"
                )
            else:
                message = (
                    f"⬆ Objet centre - avance à {forward_speed:.2f} - "
                    f"{distance_text}"
                )
            self.bridge.state_changed.emit(
                message, target["hex"]
            )

        self.last_command_time = now


# ════════════════════════════════════════════════════════════
#  THREAD CAPTURE CAMÉRA
# ════════════════════════════════════════════════════════════
class CameraThread(threading.Thread):
    def __init__(self, camera_idx, display_queue, detection_queue,
                 stop_event, bridge):
        super().__init__(daemon=True)
        self.camera_idx = camera_idx
        self.display_queue = display_queue
        self.detection_queue = detection_queue
        self.stop_event = stop_event
        self.bridge = bridge
        self.last_detection_submit = 0

    def run(self):
        cap = cv2.VideoCapture(self.camera_idx, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap = cv2.VideoCapture(self.camera_idx)
        if not cap.isOpened():
            self.bridge.log_message.emit("❌ Caméra introuvable")
            return

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        while not self.stop_event.is_set():
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.05)
                continue

            frame = cv2.flip(frame, 1)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            now = time.time()
            if (now - self.last_detection_submit >= DETECTION_INTERVAL
                    and self.detection_queue.empty()):
                try:
                    # Ultralytics attend un tableau OpenCV en ordre BGR.
                    self.detection_queue.put_nowait(
                        (frame.copy(), frame.shape[1])
                    )
                    self.last_detection_submit = now
                except Full:
                    pass

            if self.display_queue.full():
                try:
                    self.display_queue.get_nowait()
                except Empty:
                    pass
            try:
                self.display_queue.put_nowait(rgb)
            except Full:
                pass

        cap.release()


# ════════════════════════════════════════════════════════════
#  THREAD DÉTECTION YOLO : téléphone, carte bancaire, cube et personne
# ════════════════════════════════════════════════════════════
class DetectionThread(threading.Thread):
    def __init__(self, detection_queue, stop_event, bridge, engine):
        super().__init__(daemon=True)
        self.detection_queue = detection_queue
        self.stop_event = stop_event
        self.bridge = bridge
        self.engine = engine
        self.boxes = []
        self.lock = threading.Lock()
        self.model = None
        self.detection_classes = dict(DETECTION_CLASSES)

    def _load_model(self):
        try:
            if YOLO is None:
                raise RuntimeError(
                    f"Import Ultralytics impossible : {YOLO_IMPORT_ERROR}"
                )
            if not YOLO_MODEL.is_file():
                raise FileNotFoundError(
                    f"Modele YOLO introuvable : {YOLO_MODEL}"
                )
            self.model = YOLO(str(YOLO_MODEL))
            if YOLO_MODEL.name == "yolov8n.pt":
                self.detection_classes = {
                    class_id: "Personne" if name == "person" else "Telephone"
                    for class_id, name in self.model.names.items()
                    if name in ("person", "cell phone")
                }
            message = (
                f"YOLO charge avec Python {sys.version_info.major}."
                f"{sys.version_info.minor} : {YOLO_MODEL.name} "
                f"({sys.executable})"
            )
            print(f"[OK] {message}")
            self.bridge.log_message.emit(message)
        except Exception as e:
            message = f"YOLO non disponible : {type(e).__name__}: {e}"
            print(f"[ERREUR] {message}")
            traceback.print_exc()
            self.bridge.log_message.emit(message)
            self.model = None

    def run(self):
        self._load_model()
        if self.model is None:
            return

        while not self.stop_event.is_set():
            try:
                bgr_frame, frame_width = self.detection_queue.get(timeout=0.1)
            except Empty:
                continue

            try:
                results = self.model.predict(
                    bgr_frame,
                    classes=list(self.detection_classes),
                    conf=DETECTION_CONFIDENCE,
                    imgsz=640,
                    verbose=False
                )

                new_detections = []
                for r in results:
                    if r.boxes is not None:
                        coordinates = r.boxes.xyxy.cpu().numpy()
                        class_ids   = r.boxes.cls.int().cpu().tolist()
                        confidences = r.boxes.conf.cpu().tolist()

                        for coords, class_id, confidence in zip(
                                coordinates, class_ids, confidences):

                            label = self.detection_classes.get(
                                class_id, f"objet_{class_id}"
                            )
                            class_info = CLASS_COLORS.get(class_id)
                            color = class_info["color"] if class_info else DEFAULT_COLOR
                            hex_c = class_info["hex"]   if class_info else DEFAULT_HEX

                            new_detections.append({
                                "box":        tuple(map(int, coords)),
                                "class_id":   class_id,
                                "label":      label,
                                "confidence": float(confidence),
                                "color":      color,
                                "hex":        hex_c,
                            })

                self.engine.process(
                    new_detections, frame_width, bgr_frame.shape[0]
                )

                with self.lock:
                    self.boxes = new_detections

            except Exception as e:
                print(f"❌ Erreur YOLO : {e}")

    def get_boxes(self):
        with self.lock:
            return list(self.boxes)


# ════════════════════════════════════════════════════════════
#  WIDGET CAMÉRA
# ════════════════════════════════════════════════════════════
class CameraWidget(QLabel):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(640, 480)
        self.setAlignment(Qt.AlignCenter)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setStyleSheet("""
            background-color: #0d1117;
            border: 2px solid #21262d;
            border-radius: 8px;
            color: #8b949e;
            font-family: Consolas;
            font-size: 14px;
        """)
        self._blank()

    def _blank(self):
        self.setPixmap(QPixmap())
        self.setText("📷 Cliquez sur DÉMARRER pour activer la caméra")

    def update_frame(self, rgb_frame, detections):
        display = rgb_frame.copy()
        for det in detections:
            x1, y1, x2, y2 = det["box"]
            color = det["color"]
            label = f"{det['label']} {det['confidence']*100:.0f}%"
            thickness = 3 if det.get("is_target") else 2
            if det.get("is_target"):
                if det.get("visual_safety_stop"):
                    color = (248, 81, 73)
                    label += " STOP"
                angle = det.get("angle_deg", 0.0)
                distance = det.get("distance_m")
                area_ratio = det.get("area_ratio")
                distance_text = f"{distance:.2f}m" if distance else "?m"
                label += f" A:{angle:+.1f}deg D:{distance_text}"
                if area_ratio is not None:
                    label += f" S:{area_ratio * 100:.0f}%"
                target_x = (x1 + x2) // 2
                target_y = (y1 + y2) // 2
                cv2.line(
                    display,
                    (display.shape[1] // 2, display.shape[0] // 2),
                    (target_x, target_y),
                    color,
                    2,
                )
            cv2.rectangle(display, (x1, y1), (x2, y2), color, thickness)
            cv2.putText(display, label, (x1, max(18, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        h, w = display.shape[:2]
        focal_px = w / (
            2.0 * math.tan(math.radians(CAMERA_HORIZONTAL_FOV_DEG) / 2.0)
        )
        margin = int(focal_px * math.tan(math.radians(CENTER_ANGLE_DEG)))
        lx, rx = w // 2 - margin, w // 2 + margin
        cv2.line(display, (lx, 0),  (lx, h),  (88, 166, 255), 1)
        cv2.line(display, (rx, 0),  (rx, h),  (88, 166, 255), 1)
        cv2.putText(display, "G",      (10, 20),      cv2.FONT_HERSHEY_SIMPLEX, 0.5, (88,166,255), 1)
        cv2.putText(display, "CENTRE", (lx+4, 20),    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (88,166,255), 1)
        cv2.putText(display, "D",      (rx+4, 20),    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (88,166,255), 1)

        h, w, ch = display.shape
        qi = QImage(display.data, w, h, ch * w, QImage.Format_RGB888)
        self.setPixmap(
            QPixmap.fromImage(qi).scaled(
                self.width(), self.height(),
                Qt.KeepAspectRatio, Qt.SmoothTransformation))
        self.setText("")


# ════════════════════════════════════════════════════════════
#  BOUTON STYLISÉ
# ════════════════════════════════════════════════════════════
def make_button(text, color, text_color="black"):
    btn = QPushButton(text)
    btn.setFont(QFont("Consolas", 11, QFont.Bold))
    btn.setFixedHeight(42)
    btn.setCursor(Qt.PointingHandCursor)
    btn.setStyleSheet(f"""
        QPushButton {{
            background-color: {color};
            color: {text_color};
            border: none;
            border-radius: 6px;
            padding: 0 16px;
        }}
        QPushButton:hover   {{ background-color: {color}cc; }}
        QPushButton:pressed {{ background-color: {color}88; }}
        QPushButton:disabled {{
            background-color: #21262d;
            color: #484f58;
        }}
    """)
    return btn


# ════════════════════════════════════════════════════════════
#  FENÊTRE PRINCIPALE
# ════════════════════════════════════════════════════════════
class MainWindow(QMainWindow):
    COLORS = {
        'bg':     '#0d1117', 'panel':  '#161b22', 'card':   '#21262d',
        'blue':   '#58a6ff', 'green':  '#56d364', 'orange': '#f0883e',
        'red':    '#f85149', 'purple': '#a371f7', 'text':   '#f0f6fc',
        'muted':  '#8b949e',
    }

    def __init__(self):
        super().__init__()
        self.setWindowTitle("🤖 Smart Robot Car — Contrôleur Intelligent")
        self.setMinimumSize(1400, 860)
        self.setStyleSheet(f"background-color: {self.COLORS['bg']}; color: {self.COLORS['text']};")

        self.bridge  = SignalBridge()
        self.serial  = SerialController(SERIAL_PORT, BAUDRATE)
        self.serial.data_callback = self.bridge.serial_data.emit
        self.engine  = DecisionEngine(self.serial, self.bridge)

        self._camera_running  = False
        self._stop_event      = threading.Event()
        self._cam_thread      = None
        self._det_thread      = None
        self._display_queue   = Queue(maxsize=2)
        self._detection_queue = Queue(maxsize=1)

        self._build_ui()

        self.bridge.frame_ready.connect(self._on_frame)
        self.bridge.state_changed.connect(self._on_state_change)
        self.bridge.log_message.connect(self._log)
        self.bridge.serial_connection_result.connect(
            self._on_serial_connection_result
        )
        self.bridge.serial_data.connect(self._on_serial_data)

        self._display_timer = QTimer()
        self._display_timer.timeout.connect(self._refresh_display)
        self._display_timer.setInterval(30)

        self._clock_timer = QTimer()
        self._clock_timer.timeout.connect(self._update_clock)
        self._clock_timer.start(1000)
        self._update_clock()

        self._on_state_change(*RobotState.CAMERA_OFF)

    # ── Construction UI ──────────────────────────────────────
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)
        root.addWidget(self._make_header())
        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self._make_left_panel(), 0)
        body.addWidget(self._make_camera_panel(), 1)
        body.addWidget(self._make_right_panel(), 0)
        root.addLayout(body)

    def _card(self, title, color=None):
        c = color or self.COLORS['blue']
        box = QGroupBox(title)
        box.setFont(QFont("Consolas", 11, QFont.Bold))
        box.setStyleSheet(f"""
            QGroupBox {{
                background-color: {self.COLORS['panel']};
                border: 1px solid {self.COLORS['card']};
                border-radius: 8px;
                margin-top: 14px;
                padding: 8px;
                color: {c};
            }}
            QGroupBox::title {{ subcontrol-origin: margin; left: 12px; padding: 0 4px; }}
        """)
        return box

    def _make_header(self):
        frame = QFrame()
        frame.setFixedHeight(72)
        frame.setStyleSheet(f"QFrame {{ background-color: {self.COLORS['panel']}; border-radius: 8px; }}")
        hl = QHBoxLayout(frame)
        hl.setContentsMargins(20, 0, 20, 0)

        title = QLabel("🤖 SMART ROBOT CAR")
        title.setFont(QFont("Consolas", 22, QFont.Bold))
        title.setStyleSheet(f"color: {self.COLORS['blue']}; background: transparent;")
        sub = QLabel("Contrôleur Intelligent — Téléphone, carte, cube et personne")
        sub.setFont(QFont("Consolas", 10))
        sub.setStyleSheet(f"color: {self.COLORS['muted']}; background: transparent;")
        v = QVBoxLayout(); v.addWidget(title); v.addWidget(sub)
        hl.addLayout(v)
        hl.addStretch()

        self.btn_connect = make_button(
            "CONNECTER ESP32", self.COLORS['blue'], "white"
        )
        self.btn_connect.setFixedSize(170, 36)
        self.btn_connect.clicked.connect(self._toggle_serial_connection)
        hl.addWidget(self.btn_connect)

        self.serial_status = QLabel("● ESP32 DÉCONNECTÉ")
        self.serial_status.setFont(QFont("Consolas", 10, QFont.Bold))
        self.serial_status.setStyleSheet(
            f"color: {self.COLORS['orange']}; background: transparent;"
        )
        self.clock_label = QLabel()
        self.clock_label.setFont(QFont("Consolas", 9))
        self.clock_label.setStyleSheet(f"color: {self.COLORS['muted']}; background: transparent;")
        rv = QVBoxLayout(); rv.setAlignment(Qt.AlignRight)
        rv.addWidget(self.serial_status); rv.addWidget(self.clock_label)
        hl.addLayout(rv)
        return frame

    def _toggle_serial_connection(self):
        if self.serial.connected:
            if self.engine.auto_mode:
                self._toggle_auto()
            self.serial.stop()
            self.serial.send("mode flysky")
            self.serial.close()
            self._update_serial_status(False)
            self._log("ESP32 deconnecte")
            return

        self.btn_connect.setEnabled(False)
        self.btn_connect.setText("CONNEXION...")
        self.serial_status.setText("● RECHERCHE ESP32")
        self.serial_status.setStyleSheet(
            f"color: {self.COLORS['orange']}; background: transparent;"
        )

        def connect_worker():
            connected, message = self.serial.connect()
            self.bridge.serial_connection_result.emit(connected, message)

        threading.Thread(target=connect_worker, daemon=True).start()

    def _on_serial_connection_result(self, connected, message):
        self.btn_connect.setEnabled(True)
        self._update_serial_status(connected)
        self._log(message)

    def _update_serial_status(self, connected):
        if hasattr(self, "btn_auto"):
            self.btn_auto.setEnabled(connected)
        if connected:
            self.serial_status.setText(f"● CONNECTÉ {self.serial.port}")
            self.serial_status.setStyleSheet(
                f"color: {self.COLORS['green']}; background: transparent;"
            )
            self.btn_connect.setText("DÉCONNECTER")
            self.btn_connect.setStyleSheet(
                f"background-color: {self.COLORS['red']}; color: white; "
                "border: none; border-radius: 6px;"
            )
        else:
            self.serial_status.setText("● ESP32 DÉCONNECTÉ")
            self.serial_status.setStyleSheet(
                f"color: {self.COLORS['orange']}; background: transparent;"
            )
            self.btn_connect.setText("CONNECTER ESP32")
            self.btn_connect.setStyleSheet(
                f"background-color: {self.COLORS['blue']}; color: white; "
                "border: none; border-radius: 6px;"
            )

    def _make_left_panel(self):
        w = QWidget(); w.setFixedWidth(280)
        layout = QVBoxLayout(w)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        ctrl = self._card("⚡ COMMANDES", self.COLORS['green'])
        vl = QVBoxLayout(ctrl); vl.setSpacing(8)
        self.btn_start = make_button("▶  DÉMARRER", self.COLORS['green'])
        self.btn_stop  = make_button("🛑  ARRÊT D'URGENCE", self.COLORS['red'], "white")
        self.btn_auto  = make_button("🤖  MODE AUTOMATIQUE", self.COLORS['card'], self.COLORS['text'])
        self.btn_quit  = make_button("✖   QUITTER", self.COLORS['card'], self.COLORS['muted'])
        self.btn_start.clicked.connect(self._toggle_camera)
        self.btn_stop.clicked.connect(self._emergency_stop)
        self.btn_auto.clicked.connect(self._toggle_auto)
        self.btn_quit.clicked.connect(self.close) # type: ignore
        self.btn_stop.setEnabled(False)
        self.btn_auto.setEnabled(self.serial.connected)
        for b in [self.btn_start, self.btn_stop, self.btn_auto, self.btn_quit]:
            vl.addWidget(b)
        layout.addWidget(ctrl)

        spd = self._card("🎚️ VITESSE", self.COLORS['orange'])
        svl = QVBoxLayout(spd)

        def speed_row(label_text, default, attr):
            row = QHBoxLayout()
            lbl = QLabel(label_text)
            lbl.setFont(QFont("Consolas", 9))
            lbl.setStyleSheet(f"color: {self.COLORS['muted']}; background: transparent;")
            lbl.setFixedWidth(80)
            slider = QSlider(Qt.Horizontal)
            slider.setRange(10, 100); slider.setValue(default)
            slider.setStyleSheet(f"""
                QSlider::groove:horizontal {{ background: {self.COLORS['card']}; height: 6px; border-radius: 3px; }}
                QSlider::handle:horizontal {{ background: {self.COLORS['orange']}; width: 14px; height: 14px; margin: -4px 0; border-radius: 7px; }}
                QSlider::sub-page:horizontal {{ background: {self.COLORS['orange']}; border-radius: 3px; }}
            """)
            val_lbl = QLabel(str(default))
            val_lbl.setFont(QFont("Consolas", 9, QFont.Bold))
            val_lbl.setStyleSheet(f"color: {self.COLORS['text']}; background: transparent;")
            val_lbl.setFixedWidth(30)
            def update_speed(value, value_label=val_lbl, attribute=attr):
                value_label.setText(str(value))
                setattr(self, attribute, value)
                if attribute == '_fwd_speed':
                    self.engine.max_forward_speed = value
                elif attribute == '_trn_speed':
                    self.engine.max_turn_speed = value

            slider.valueChanged.connect(update_speed)
            setattr(self, attr, default)
            row.addWidget(lbl); row.addWidget(slider); row.addWidget(val_lbl)
            svl.addLayout(row)

        speed_row("Avance :", FORWARD_SPEED, '_fwd_speed')
        speed_row("Rotation :", TURN_SPEED, '_trn_speed')
        layout.addWidget(spd)

        velocity = self._card("⚙️ VX / VY / OMEGA", self.COLORS['purple'])
        velocity_layout = QGridLayout(velocity)
        velocity_layout.setSpacing(6)

        self.vx_input = QSpinBox()
        self.vy_input = QSpinBox()
        self.omega_input = QSpinBox()

        velocity_fields = [
            ("Vx", self.vx_input),
            ("Vy", self.vy_input),
            ("Omega", self.omega_input),
        ]
        for row, (label_text, spinbox) in enumerate(velocity_fields):
            label = QLabel(label_text)
            label.setFont(QFont("Consolas", 9, QFont.Bold))
            label.setStyleSheet(
                f"color: {self.COLORS['muted']}; background: transparent;"
            )
            spinbox.setRange(-100, 100)
            spinbox.setValue(0)
            spinbox.setAlignment(Qt.AlignCenter)
            spinbox.setFont(QFont("Consolas", 9))
            spinbox.setStyleSheet(f"""
                QSpinBox {{
                    color: {self.COLORS['text']};
                    background-color: {self.COLORS['bg']};
                    border: 1px solid {self.COLORS['card']};
                    border-radius: 4px;
                    padding: 4px;
                }}
            """)
            velocity_layout.addWidget(label, row, 0)
            velocity_layout.addWidget(spinbox, row, 1)

        btn_send_velocity = make_button(
            "ENVOYER", self.COLORS['purple'], "white"
        )
        btn_reset_velocity = make_button(
            "RAZ", self.COLORS['card'], self.COLORS['text']
        )
        btn_send_velocity.setFixedHeight(36)
        btn_reset_velocity.setFixedHeight(36)
        btn_send_velocity.clicked.connect(self._send_velocity_command)
        btn_reset_velocity.clicked.connect(self._reset_velocity_inputs)
        velocity_layout.addWidget(btn_send_velocity, 3, 0)
        velocity_layout.addWidget(btn_reset_velocity, 3, 1)
        layout.addWidget(velocity)

        man = self._card("🕹️ MANUEL", self.COLORS['blue'])
        gl = QGridLayout(man); gl.setSpacing(6)
        btn_fwd = make_button("↑", self.COLORS['blue'],   "white")
        btn_bwd = make_button("↓", self.COLORS['card'],   self.COLORS['text'])
        btn_lft = make_button("←", self.COLORS['blue'],   "white")
        btn_rgt = make_button("→", self.COLORS['blue'],   "white")
        btn_stp = make_button("■", self.COLORS['red'],    "white")
        for b in [btn_fwd, btn_bwd, btn_lft, btn_rgt, btn_stp]:
            b.setFixedSize(60, 48)
        btn_fwd.clicked.connect(lambda: self.serial.send(f"v 0 {self._fwd_speed} 0"))
        btn_bwd.clicked.connect(lambda: self.serial.send(f"v 0 -{self._fwd_speed} 0"))
        btn_lft.clicked.connect(
            lambda: self.serial.send(f"v 0 0 {self._trn_speed}")
        )
        btn_rgt.clicked.connect(
            lambda: self.serial.send(f"v 0 0 {-self._trn_speed}")
        )
        btn_stp.clicked.connect(self.serial.stop)
        gl.addWidget(btn_fwd, 0, 1); gl.addWidget(btn_lft, 1, 0)
        gl.addWidget(btn_stp, 1, 1); gl.addWidget(btn_rgt, 1, 2)
        gl.addWidget(btn_bwd, 2, 1)
        layout.addWidget(man)
        layout.addStretch()
        return w

    def _make_camera_panel(self):
        w = QWidget()
        vl = QVBoxLayout(w)
        vl.setContentsMargins(0, 0, 0, 0); vl.setSpacing(6)
        cam_card = self._card("📹 FLUX CAMÉRA — Détection ciblée en temps réel", self.COLORS['blue'])
        cl = QVBoxLayout(cam_card)
        self.cam_widget = CameraWidget()
        cl.addWidget(self.cam_widget)
        vl.addWidget(cam_card, 1)

        bar = QFrame(); bar.setFixedHeight(32)
        bar.setStyleSheet(f"background-color: {self.COLORS['panel']}; border-radius: 6px;")
        hl = QHBoxLayout(bar); hl.setContentsMargins(12, 0, 12, 0)
        self.cam_status_lbl = QLabel("● CAMÉRA INACTIVE")
        self.cam_status_lbl.setFont(QFont("Consolas", 9, QFont.Bold))
        self.cam_status_lbl.setStyleSheet(f"color: {self.COLORS['red']}; background: transparent;")
        self.fps_lbl = QLabel("0 FPS")
        self.fps_lbl.setFont(QFont("Consolas", 9))
        self.fps_lbl.setStyleSheet(f"color: {self.COLORS['muted']}; background: transparent;")
        self.det_count_lbl = QLabel("Objets : 0")
        self.det_count_lbl.setFont(QFont("Consolas", 9))
        self.det_count_lbl.setStyleSheet(f"color: {self.COLORS['muted']}; background: transparent;")
        hl.addWidget(self.cam_status_lbl); hl.addStretch()
        hl.addWidget(self.det_count_lbl); hl.addWidget(self.fps_lbl)
        vl.addWidget(bar)

        self._frame_count = 0
        self._fps_timer = QTimer()
        self._fps_timer.timeout.connect(self._update_fps)
        self._fps_timer.start(1000)
        return w

    def _make_right_panel(self):
        w = QWidget(); w.setFixedWidth(300)
        vl = QVBoxLayout(w)
        vl.setContentsMargins(0, 0, 0, 0); vl.setSpacing(10)

        state_card = self._card("📡 ÉTAT DU ROBOT", self.COLORS['purple'])
        sl = QVBoxLayout(state_card)
        self.state_icon = QLabel("🛑")
        self.state_icon.setFont(QFont("Segoe UI Emoji", 36))
        self.state_icon.setAlignment(Qt.AlignCenter)
        self.state_icon.setStyleSheet("background: transparent;")
        self.state_label = QLabel("Robot arrêté")
        self.state_label.setFont(QFont("Consolas", 13, QFont.Bold))
        self.state_label.setAlignment(Qt.AlignCenter)
        self.state_label.setStyleSheet(f"color: {self.COLORS['red']}; background: transparent;")
        self.state_label.setWordWrap(True)
        self.auto_badge = QLabel("MODE : MANUEL")
        self.auto_badge.setFont(QFont("Consolas", 9, QFont.Bold))
        self.auto_badge.setAlignment(Qt.AlignCenter)
        self.auto_badge.setStyleSheet(f"""
            color: {self.COLORS['muted']};
            background-color: {self.COLORS['card']};
            border-radius: 4px; padding: 4px 10px;
        """)
        sl.addWidget(self.state_icon); sl.addWidget(self.state_label)
        sl.addSpacing(6); sl.addWidget(self.auto_badge)
        vl.addWidget(state_card)

        # ✅ MODIF 3 — panneau "Dernières détections" à la place des stats fixes
        det_card = self._card("🔍 DÉTECTIONS RÉCENTES", self.COLORS['green'])
        dl = QVBoxLayout(det_card)
        self.detection_list = QTextEdit()
        self.detection_list.setReadOnly(True)
        self.detection_list.setFont(QFont("Consolas", 9))
        self.detection_list.setFixedHeight(90)
        self.detection_list.setStyleSheet(f"""
            QTextEdit {{
                background-color: {self.COLORS['bg']};
                color: {self.COLORS['text']};
                border: none; border-radius: 4px;
            }}
        """)
        dl.addWidget(self.detection_list)
        vl.addWidget(det_card)

        enc_card = self._card("ODOMETRIE ENCODEURS", self.COLORS['purple'])
        enc_layout = QVBoxLayout(enc_card)
        enc_layout.setSpacing(5)
        self.encoder_source_lbl = QLabel("SRC: --")
        self.encoder_source_lbl.setFont(QFont("Consolas", 9, QFont.Bold))
        self.encoder_source_lbl.setStyleSheet(
            f"color: {self.COLORS['muted']}; background: transparent;"
        )
        enc_layout.addWidget(self.encoder_source_lbl)

        enc_grid = QGridLayout()
        enc_grid.setHorizontalSpacing(6)
        enc_grid.setVerticalSpacing(3)
        self.encoder_labels = {}

        def add_encoder_value(key, title, row, col):
            name = QLabel(title)
            name.setFont(QFont("Consolas", 8, QFont.Bold))
            name.setStyleSheet(
                f"color: {self.COLORS['muted']}; background: transparent;"
            )
            value = QLabel("--")
            value.setFont(QFont("Consolas", 8, QFont.Bold))
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setMinimumWidth(58)
            value.setStyleSheet(
                f"color: {self.COLORS['text']}; background: transparent;"
            )
            enc_grid.addWidget(name, row, col * 2)
            enc_grid.addWidget(value, row, col * 2 + 1)
            self.encoder_labels[key] = value

        add_encoder_value("vx", "Vx", 0, 0)
        add_encoder_value("vy", "Vy", 0, 1)
        add_encoder_value("w", "W", 0, 2)
        add_encoder_value("rpm_fl", "FL", 1, 0)
        add_encoder_value("rpm_fr", "FR", 1, 1)
        add_encoder_value("rpm_bl", "BL", 2, 0)
        add_encoder_value("rpm_br", "BR", 2, 1)
        enc_layout.addLayout(enc_grid)
        vl.addWidget(enc_card)

        serial_card = self._card("🔌 MONITEUR ESP32", self.COLORS['blue'])
        serial_layout = QVBoxLayout(serial_card)
        self.serial_monitor = QTextEdit()
        self.serial_monitor.setReadOnly(True)
        self.serial_monitor.setFont(QFont("Consolas", 8))
        self.serial_monitor.document().setMaximumBlockCount(200)
        self.serial_monitor.setFixedHeight(105)
        self.serial_monitor.setStyleSheet(f"""
            QTextEdit {{
                background-color: {self.COLORS['bg']};
                color: {self.COLORS['text']};
                border: none; border-radius: 4px;
            }}
        """)
        clear_serial = make_button(
            "EFFACER", self.COLORS['card'], self.COLORS['muted']
        )
        clear_serial.setFixedHeight(28)
        clear_serial.clicked.connect(self.serial_monitor.clear)
        serial_layout.addWidget(self.serial_monitor)
        serial_layout.addWidget(clear_serial)
        vl.addWidget(serial_card)

        log_card = self._card("📋 JOURNAL", self.COLORS['orange'])
        ll = QVBoxLayout(log_card)
        self.log_widget = QTextEdit()
        self.log_widget.setReadOnly(True)
        self.log_widget.setFont(QFont("Consolas", 8))
        self.log_widget.setStyleSheet(f"""
            QTextEdit {{
                background-color: {self.COLORS['bg']};
                color: {self.COLORS['muted']};
                border: none; border-radius: 4px;
            }}
        """)
        self.log_widget.document().setMaximumBlockCount(150)
        self.log_widget.setFixedHeight(85)
        ll.addWidget(self.log_widget)
        vl.addWidget(log_card)
        vl.addStretch()
        return w

    # ── Logique caméra ────────────────────────────────────────
    def _toggle_camera(self):
        if not self._camera_running:
            self._start_camera()
        else:
            self._stop_camera()

    def _start_camera(self):
        self._stop_event.clear()
        self._display_queue   = Queue(maxsize=2)
        self._detection_queue = Queue(maxsize=1)
        self._det_thread = DetectionThread(
            self._detection_queue, self._stop_event, self.bridge, self.engine)
        self._det_thread.start()
        self._cam_thread = CameraThread(
            CAMERA_INDEX, self._display_queue,
            self._detection_queue, self._stop_event, self.bridge)
        self._cam_thread.start()
        self._camera_running = True
        self._display_timer.start()
        self.btn_start.setText("⏹  ARRÊTER CAMÉRA")
        self.btn_stop.setEnabled(True)
        self.cam_status_lbl.setText("● CAMÉRA ACTIVE")
        self.cam_status_lbl.setStyleSheet(f"color: {self.COLORS['green']}; background: transparent;")
        self._log("✅ Caméra démarrée — téléphone, carte, cube et personne")
        self._on_state_change(*RobotState.NO_DETECTION)

    def _stop_camera(self):
        self._stop_event.set()
        self._camera_running = False
        self._display_timer.stop()
        if self._cam_thread: self._cam_thread.join(timeout=2)
        if self._det_thread: self._det_thread.join(timeout=2)
        self.cam_widget._blank()
        self.btn_start.setText("▶  DÉMARRER")
        self.btn_stop.setEnabled(False)
        self.cam_status_lbl.setText("● CAMÉRA INACTIVE")
        self.cam_status_lbl.setStyleSheet(f"color: {self.COLORS['red']}; background: transparent;")
        self._log("📷 Caméra arrêtée")
        self._on_state_change(*RobotState.CAMERA_OFF)
        if self.engine.auto_mode:
            self._toggle_auto()

    def _emergency_stop(self):
        if self.engine.auto_mode:
            self._toggle_auto()
        self.serial.stop()
        self._reset_velocity_inputs()
        self._on_state_change(*RobotState.STOPPED)
        self._log("🛑 ARRÊT D'URGENCE")

    def _send_velocity_command(self):
        if self.engine.auto_mode:
            self._toggle_auto()

        vx = self.vx_input.value()
        vy = self.vy_input.value()
        omega = self.omega_input.value()
        command = f"v {vx} {vy} {omega}"
        self.serial.send(command)
        self._log(f"Commande vitesse : Vx={vx}, Vy={vy}, Omega={omega}")

    def _reset_velocity_inputs(self):
        self.vx_input.setValue(0)
        self.vy_input.setValue(0)
        self.omega_input.setValue(0)

    def _toggle_auto(self):
        if not self.engine.auto_mode and not self.serial.connected:
            self._log("Connexion ESP32 requise pour le mode automatique")
            return

        self.engine.auto_mode = not self.engine.auto_mode
        if self.engine.auto_mode:
            if not self._camera_running:
                self._start_camera()
            self.serial.stop()
            self.engine.last_target_time = time.time()
            self.engine.last_command_time = 0
            self.engine.filtered_angle_deg = None
            self.btn_auto.setText("⏸️  MODE MANUEL")
            self.auto_badge.setText("MODE : AUTOMATIQUE 🤖")
            self.auto_badge.setStyleSheet(f"""
                color: white; background-color: {self.COLORS['purple']};
                border-radius: 4px; padding: 4px 10px;
            """)
            self._log("🤖 Mode automatique activé")
        else:
            self.btn_auto.setText("🤖  MODE AUTOMATIQUE")
            self.auto_badge.setText("MODE : MANUEL")
            self.auto_badge.setStyleSheet(f"""
                color: {self.COLORS['muted']}; background-color: {self.COLORS['card']};
                border-radius: 4px; padding: 4px 10px;
            """)
            self.serial.stop()
            self.engine.filtered_angle_deg = None
            self._log("⏸️ Mode manuel activé")

    # ── Rafraîchissement ──────────────────────────────────────
    def _refresh_display(self):
        if not self._camera_running:
            return
        frame = None
        while True:
            try:
                frame = self._display_queue.get_nowait()
            except Empty:
                break
        if frame is None:
            return

        boxes = self._det_thread.get_boxes() if self._det_thread else []
        self.cam_widget.update_frame(frame, boxes)
        self._frame_count += 1
        self.det_count_lbl.setText(f"Objets : {len(boxes)}")

        # ✅ MODIF 3 — afficher la liste des objets détectés
        if boxes:
            lines = []
            seen = {}
            for b in boxes:
                name = b["label"]
                seen[name] = seen.get(name, 0) + 1
            for name, count in seen.items():
                suffix = f" ×{count}" if count > 1 else ""
                lines.append(f"• {name}{suffix}")
            self.detection_list.setPlainText("\n".join(lines))
        else:
            self.detection_list.setPlainText("Aucun objet détecté")

    # ── Slots ─────────────────────────────────────────────────
    def _on_frame(self, frame, boxes):
        self.cam_widget.update_frame(frame, boxes)

    def _on_state_change(self, text, color):
        parts = text.split(" ", 1)
        icon = parts[0] if len(parts) > 1 else "●"
        msg  = parts[1] if len(parts) > 1 else text
        self.state_icon.setText(icon)
        self.state_label.setText(msg)
        self.state_label.setStyleSheet(f"color: {color}; background: transparent;")

    def _on_serial_data(self, direction, message):
        colors = {
            "TX": self.COLORS['blue'],
            "RX": self.COLORS['green'],
            "ERR": self.COLORS['red'],
        }
        color = colors.get(direction, self.COLORS['muted'])
        timestamp = time.strftime("%H:%M:%S")
        self.serial_monitor.append(
            f"<span style='color:{self.COLORS['muted']}'>[{timestamp}]</span> "
            f"<b style='color:{color}'>{escape(direction)}</b> "
            f"{escape(message)}"
        )
        self.serial_monitor.verticalScrollBar().setValue(
            self.serial_monitor.verticalScrollBar().maximum()
        )
        if direction == "ERR":
            self.serial.close()
            self.engine.auto_mode = False
            self._update_serial_status(False)
            self.btn_auto.setText("🤖  MODE AUTOMATIQUE")
            self.auto_badge.setText("MODE : MANUEL")
            self._log("Connexion ESP32 perdue - mode automatique desactive")

    def _log(self, message):
        ts = time.strftime("%H:%M:%S")
        muted = self.COLORS['muted']
        self.log_widget.append(f"<span style='color:{muted}'>[{ts}]</span> {message}")
        self.log_widget.verticalScrollBar().setValue(
            self.log_widget.verticalScrollBar().maximum())

    def _update_fps(self):
        self.fps_lbl.setText(f"{self._frame_count} FPS")
        self._frame_count = 0

    def _update_clock(self):
        self.clock_label.setText(time.strftime("%H:%M:%S — %d/%m/%Y"))

    def closeEvent(self, event):
        if self._camera_running:
            self._stop_camera()
        if self.serial.connected:
            self.serial.stop()
            self.serial.send("mode flysky")
        self.serial.close()
        event.accept()


# ════════════════════════════════════════════════════════════
#  POINT D'ENTRÉE
# ════════════════════════════════════════════════════════════
if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    palette = QPalette()
    palette.setColor(QPalette.Window,          QColor("#0d1117"))
    palette.setColor(QPalette.WindowText,      QColor("#f0f6fc"))
    palette.setColor(QPalette.Base,            QColor("#161b22"))
    palette.setColor(QPalette.AlternateBase,   QColor("#21262d"))
    palette.setColor(QPalette.Text,            QColor("#f0f6fc"))
    palette.setColor(QPalette.ButtonText,      QColor("#f0f6fc"))
    palette.setColor(QPalette.Button,          QColor("#21262d"))
    palette.setColor(QPalette.Highlight,       QColor("#58a6ff"))
    palette.setColor(QPalette.HighlightedText, QColor("#0d1117"))
    app.setPalette(palette)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
