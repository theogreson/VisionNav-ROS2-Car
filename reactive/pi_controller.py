import cv2
import time
import threading
import numpy as np
import paho.mqtt.client as mqtt
from flask import Flask, Response
# =====================================================
# MQTT
# =====================================================
MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_TOPIC = "robot/cmd"
# Telemetry topics (Dashboard only)
MQTT_STATUS_TOPIC    = "robot/status"
MQTT_DISTANCE_TOPIC  = "robot/distance"
MQTT_OBJECT_TOPIC    = "robot/object"
MQTT_DECISION_TOPIC  = "robot/decision"
MQTT_FPS_TOPIC       = "robot/fps"
mqtt_client = mqtt.Client()
mqtt_client.connect(MQTT_BROKER, MQTT_PORT, 60)
mqtt_client.loop_start()
# =====================================================
# VIDEO STREAMING SERVER (Flask + MJPEG)
# =====================================================
# The HTML dashboard's <img> tag pulls frames from this endpoint.
# It reads the latest processed frame (with boxes/lines drawn on it)
# out of a shared buffer that the main loop keeps updating.
STREAM_HOST = "0.0.0.0"
STREAM_PORT = 8080
app = Flask(__name__)
output_frame = None
frame_lock = threading.Lock()
def generate_mjpeg():
    global output_frame
    while True:
        with frame_lock:
            if output_frame is None:
                continue
            ok, encoded = cv2.imencode(".jpg", output_frame)
            if not ok:
                continue
            payload = encoded.tobytes()
        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n\r\n" + payload + b"\r\n"
        )
@app.route("/stream.mjpg")
def stream_mjpg():
    return Response(
        generate_mjpeg(),
        mimetype="multipart/x-mixed-replace; boundary=frame"
    )
def start_stream_server():
    # threaded=True lets Flask serve the streaming generator without
    # blocking; use_reloader=False so it doesn't spawn a second process.
    app.run(host=STREAM_HOST, port=STREAM_PORT, threaded=True, use_reloader=False)
threading.Thread(target=start_stream_server, daemon=True).start()
print(f"✓ MJPEG stream serving at http://<pi-ip>:{STREAM_PORT}/stream.mjpg")
# =====================================================
# DISTANCE ESTIMATION
# =====================================================
FOCAL_LENGTH = 881.0
STOP_THRESHOLD_CM = 30.0
# =====================================================
# MODEL
# =====================================================
PROTO_PATH = "deploy.prototxt"
MODEL_PATH = "mobilenet_iter_73000.caffemodel"
CONFIDENCE_THRESHOLD = 0.4
net = cv2.dnn.readNetFromCaffe(
    PROTO_PATH,
    MODEL_PATH
)
CLASSES = [
    "background", "aeroplane", "bicycle", "bird", "boat",
    "bottle", "bus", "car", "cat", "chair",
    "cow", "diningtable", "dog", "horse",
    "motorbike", "person", "pottedplant",
    "sheep", "sofa", "train", "tvmonitor"
]
OBJECT_WIDTHS = {
    "person": 45,
    "chair": 45,
    "bottle": 7,
    "dog": 30,
    "cat": 20,
    "car": 180,
    "bus": 250,
    "motorbike": 80,
    "tvmonitor": 55,
    "pottedplant": 30,
    "bicycle": 60,
    "horse": 60,
    "sheep": 40,
    "cow": 70,
    "sofa": 180,
    "diningtable": 120,
    "train": 300,
    "boat": 200,
    "bird": 20,
    "aeroplane": 1000
}
# =====================================================
# ROBOT STATES
# =====================================================
STATE_FORWARD = 0
STATE_STOP = 1
STATE_TURN_LEFT = 2
STATE_TURN_RIGHT = 3
robot_state = STATE_FORWARD
state_start_time = time.time()
decision_samples = []
no_decision_start = None
TURN_DURATION = 1.5
STOP_DURATION = 3.0
# =====================================================
# MQTT COMMAND
# =====================================================
last_command = ""
last_sent_command = None
def send_command(cmd):
    global last_sent_command
    if cmd == last_sent_command:
        return
    mqtt_client.publish(MQTT_TOPIC, cmd)
    print("MQTT ->", cmd)
    last_sent_command = cmd
def publishTelemetry(topic, message):
    mqtt_client.publish(topic, str(message))
# =====================================================
# CAMERA
# =====================================================
cap = cv2.VideoCapture(0)
if not cap.isOpened():
    print("Camera not found")
    exit()
print("✓ Camera opened")
# If your camera is physically mounted upside down, correct it HERE
# (not with CSS on the dashboard) so every consumer of the frame -
# local cv2.imshow, the MJPEG stream, and the object-detection boxes -
# all agree on orientation. Uncomment if needed:
# CAMERA_UPSIDE_DOWN = True
CAMERA_UPSIDE_DOWN = True
# =====================================================
# FPS
# =====================================================
prev_frame_time = time.time()
# =====================================================
# OBJECT DETECTION
# =====================================================
def detectObstacles(frame):
    h, w = frame.shape[:2]
    # -----------------------------
    # Divide image into 3 regions
    # -----------------------------
    left_limit = w // 3
    right_limit = 2 * w // 3
    cv2.line(frame, (left_limit, 0), (left_limit, h), (255,255,0), 2)
    cv2.line(frame, (right_limit, 0), (right_limit, h), (255,255,0), 2)
    blob = cv2.dnn.blobFromImage(
        cv2.resize(frame, (300,300)),
        0.007843,
        (300,300),
        127.5
    )
    net.setInput(blob)
    detections = net.forward()
    obstacle_detected = False
    distance = 999.0
    obstacle_position = "NONE"
    left_free = 0
    right_free = 0
    obstacle_width = 0
    for i in range(detections.shape[2]):
        confidence = detections[0,0,i,2]
        if confidence < CONFIDENCE_THRESHOLD:
            continue
        class_id = int(detections[0,0,i,1])
        # Ignore only background
        if class_id == 0:
            continue
        obstacle_detected = True
        box = detections[0,0,i,3:7] * np.array([w,h,w,h])
        startX,startY,endX,endY = box.astype(int)
        pixel_width = endX - startX
        if pixel_width > 0:
            label = CLASSES[class_id]
            real_width = OBJECT_WIDTHS.get(label, 30)   # default = 30 cm
            distance = (real_width * FOCAL_LENGTH) / pixel_width
            # ---------------------------------
            # Dashboard telemetry
            # ---------------------------------
            publishTelemetry(MQTT_OBJECT_TOPIC, label)
            publishTelemetry(MQTT_DISTANCE_TOPIC, f"{distance:.1f}")
        center_x = (startX + endX) // 2
        box_width = endX - startX
        left_free = startX
        right_free = w - endX
        obstacle_width = box_width
        if center_x < left_limit:
            obstacle_position = "LEFT"
        elif center_x < right_limit:
            obstacle_position = "CENTER"
        else:
            obstacle_position = "RIGHT"
        color = (
            (0,0,255)
            if distance <= STOP_THRESHOLD_CM
            else (0,255,0)
        )
        cv2.rectangle(
            frame,
            (startX,startY),
            (endX,endY),
            color,
            2
        )
        cv2.circle(
            frame,
            (center_x, (startY+endY)//2),
            5,
            (255,0,255),
            -1
        )
        label = CLASSES[class_id]
        cv2.putText(
            frame,
            f"{label} {distance:.1f} cm",
                    (startX,startY-10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            color,
            2
        )
        break
    cv2.putText(
        frame,
        f"Obstacle: {obstacle_position}",
        (20,120),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0,255,255),
        2
    )
    if not obstacle_detected:
        publishTelemetry(MQTT_OBJECT_TOPIC, "NONE")
        publishTelemetry(MQTT_DISTANCE_TOPIC, "999")
    return (
    obstacle_detected,
    distance,
    obstacle_position,
    left_free,
    right_free,
    obstacle_width,
    frame
)
# =====================================================
# ROBOT STATE MACHINE
# =====================================================
def robotController(
    obstacle_detected,
    distance,
    obstacle_position,
    left_free,
    right_free,
    obstacle_width
):
    global robot_state
    global state_start_time
    now = time.time()
    # ============================================
    # FORWARD
    # ============================================
    if robot_state == STATE_FORWARD:
        send_command("F")
        publishTelemetry(MQTT_STATUS_TOPIC, "FORWARD")
        if obstacle_detected and distance <= STOP_THRESHOLD_CM:
            print("\nObstacle detected!")
            robot_state = STATE_STOP
            state_start_time = now
    # ============================================
    # STOP
    # ============================================
    elif robot_state == STATE_STOP:
        global no_decision_start
        publishTelemetry(MQTT_STATUS_TOPIC, "STOP")
        remaining = STOP_DURATION - (now - state_start_time)
        print(f"Analyzing... {remaining:.1f}s")
        # collect samples
        decision_samples.append((left_free, right_free))
        if len(decision_samples) >= 3:
            no_decision_start = None
        if len(decision_samples) > 5:
            decision_samples.pop(0)
        # =========================================================
        # NEW: WAIT FOR CAMERA CONFIDENCE (MAX 2s)
        # =========================================================
        # =========================================================
        # CAMERA UNCERTAINTY HANDLING
        # =========================================================
        if len(decision_samples) < 3:
            if no_decision_start is None:
                no_decision_start = now
                print("No confident data → starting timer")
            elif now - no_decision_start >= 2.0:
                print("⚠ No decision after 2s → DEFAULT RIGHT ESCAPE")
                publishTelemetry(MQTT_DECISION_TOPIC, "DEFAULT_RIGHT")
                send_command("R")
                robot_state = STATE_TURN_RIGHT
                state_start_time = now
                decision_samples.clear()
                no_decision_start = None
            return
    # =========================================================
    # NORMAL DECISION (camera confident)
    # =========================================================
    if now - state_start_time >= STOP_DURATION:
        if len(decision_samples) == 0:
            print("No decision samples → default RIGHT escape")
            publishTelemetry(MQTT_DECISION_TOPIC, "DEFAULT_RIGHT")
            send_command("R")
            robot_state = STATE_TURN_RIGHT
            state_start_time = now
            return
        avg_left = sum([s[0] for s in decision_samples]) / len(decision_samples)
        avg_right = sum([s[1] for s in decision_samples]) / len(decision_samples)
        print("\n========== ANALYSIS ==========")
        print(f"Avg Left free  : {avg_left}")
        print(f"Avg Right free : {avg_right}")
        print("==============================")
        if avg_left > avg_right:
            print("Decision : TURN LEFT")
            publishTelemetry(MQTT_DECISION_TOPIC, "TURN_LEFT")
            send_command("L")
            robot_state = STATE_TURN_LEFT
        else:
            print("Decision : TURN RIGHT (default)")
            send_command("R")
            robot_state = STATE_TURN_RIGHT
        state_start_time = now
        decision_samples.clear()
    # ============================================
    # TURN LEFT
    # ============================================
    elif robot_state == STATE_TURN_LEFT:
        no_decision_start = None
        send_command("L")
        publishTelemetry(MQTT_STATUS_TOPIC, "TURN_LEFT")
        if now - state_start_time >= TURN_DURATION:
            robot_state = STATE_FORWARD
            decision_samples.clear()
            no_decision_start = None
            send_command("F")
    # ============================================
    # TURN RIGHT
    # ============================================
    elif robot_state == STATE_TURN_RIGHT:
        no_decision_start = None
        send_command("R")
        publishTelemetry(MQTT_STATUS_TOPIC, "TURN_RIGHT")
        if now - state_start_time >= TURN_DURATION:
            robot_state = STATE_FORWARD
            decision_samples.clear()
            no_decision_start = None
            send_command("F")
print("\nRobot Started\n")
try:
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        if CAMERA_UPSIDE_DOWN:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        # -------------------------------------
        # FPS calculation
        # -------------------------------------
        current_time = time.time()
        fps = 1.0 / (current_time - prev_frame_time)
        prev_frame_time = current_time

        publishTelemetry(MQTT_FPS_TOPIC, f"{fps:.1f}")
        (
            obstacle_detected,
            distance,
            obstacle_position,
            left_free,
            right_free,
            obstacle_width,
            frame
        ) = detectObstacles(frame)
        robotController(
            obstacle_detected,
            distance,
            obstacle_position,
            left_free,
            right_free,
            obstacle_width
        )
        # Publish the processed (annotated) frame to the MJPEG stream
        # so the dashboard sees the same boxes/lines you'd see locally.
        with frame_lock:
            output_frame = frame.copy()
        cv2.imshow("Reactive Robot", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    send_command("S")
    cap.release()
    cv2.destroyAllWindows()
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
