"""MaixCAM Pro digit OCR preview plus bidirectional MSPM0 UART.

OCR always runs locally so a number card is boxed on the screen even when the
MSPM0 is disconnected.  UART ENABLE/DISABLE only controls result streaming.
"""

from maix import app, camera, display, image, nn, pinmap, sys as maix_sys, time, uart
import os
import struct

from serial_protocol import SerialProtocol


MODEL_PATH = "/root/models/pp_ocr.mud"
FONT_PATH = "/maixapp/share/font/ppocr_keys_v1.ttf"
DEVICE_ID = str(maix_sys.device_id()).lower()
if DEVICE_ID == "maixcam2":
    UART_DEVICE = "/dev/ttyS2"
    UART_RX_PIN = "B1"
    UART_RX_FUNCTION = "UART2_RX"
    UART_TX_PIN = "B0"
    UART_TX_FUNCTION = "UART2_TX"
else:
    UART_DEVICE = "/dev/ttyS1"
    UART_RX_PIN = "A18"
    UART_RX_FUNCTION = "UART1_RX"
    UART_TX_PIN = "A19"
    UART_TX_FUNCTION = "UART1_TX"
UART_BAUD = 115200
PAYLOAD_LENGTH = 16
TX_PERIOD_MS = 100
STABLE_FRAME_COUNT = 3
LOST_FRAME_COUNT = 3
OCR_DETECT_THRESHOLD = 0.25
OCR_BOX_THRESHOLD = 0.45
MIN_DIGIT_SCORE = 0.60
UART_TX_DEFAULT = False
DISPLAY_BUILD_ID = "OCR:V5"

CMD_ENABLE = 1
CMD_DISABLE = 2
CMD_RESET = 3
CMD_SET_TARGET = 4


def clear_stability(state):
    state["candidate_digit"] = 0
    state["candidate_count"] = 0
    state["change_count"] = 0
    state["stable_digit"] = 0
    state["stable_score_milli"] = 0
    state["stable_x"] = -1
    state["stable_y"] = -1


def process_commands(serial, protocol, state, now_ms):
    if serial is None:
        return

    data = serial.read()
    if not data:
        return

    for payload in protocol.feed(data):
        command_id, arg0, reserved, sequence = struct.unpack("<iiii", payload)
        if reserved != 0:
            continue

        state["rx_commands"] += 1
        state["last_command_sequence"] = sequence
        if command_id == CMD_ENABLE:
            state["uart_tx_enabled"] = True
            state["last_tx_ms"] = now_ms - TX_PERIOD_MS
        elif command_id == CMD_DISABLE:
            state["uart_tx_enabled"] = False
            clear_stability(state)
        elif command_id == CMD_RESET:
            state["target_digit"] = 0
            clear_stability(state)
        elif command_id == CMD_SET_TARGET and 1 <= arg0 <= 8:
            state["target_digit"] = arg0
            clear_stability(state)


def draw_ocr_box(img, points, color, thickness=2):
    """Draw both official OCR corner points and an obvious outer rectangle."""
    if len(points) < 8:
        return None

    x_values = points[0::2]
    y_values = points[1::2]
    x_min = max(0, min(x_values))
    y_min = max(0, min(y_values))
    width = max(1, max(x_values) - x_min)
    height = max(1, max(y_values) - y_min)

    # This is the drawing method used by the official MaixPy PP-OCR example.
    img.draw_keypoints(
        points,
        color,
        size=4,
        thickness=1,
        line_thickness=thickness,
    )
    img.draw_rect(
        x_min,
        y_min,
        width,
        height,
        color,
        thickness=thickness,
    )
    return x_min, y_min, width, height


def normalize_digit_text(text):
    """Accept ASCII or full-width single digits, ignoring surrounding blanks."""
    normalized = str(text).strip()
    full_width = {
        "１": "1",
        "２": "2",
        "３": "3",
        "４": "4",
        "５": "5",
        "６": "6",
        "７": "7",
        "８": "8",
    }
    return full_width.get(normalized, normalized)


def choose_best_digit(objects, target_digit, img):
    best = None
    for obj in objects:
        raw_text = obj.char_str()
        text = normalize_digit_text(raw_text)
        points = obj.box.to_list()
        score = float(obj.score)
        is_digit = text in ("1", "2", "3", "4", "5", "6", "7", "8")
        score_ok = score >= MIN_DIGIT_SCORE
        target_ok = not target_digit or (is_digit and int(text) == target_digit)
        accepted = is_digit and score_ok and target_ok
        color = image.COLOR_GREEN if accepted else image.COLOR_RED
        rect = draw_ocr_box(img, points, color, thickness=2)

        if rect is None:
            continue
        x_min, y_min, _, _ = rect
        label_y = max(0, y_min - 22)
        img.draw_string(
            x_min,
            label_y,
            "{} {:.2f}".format(text if text else "?", score),
            color,
        )

        if not is_digit or not score_ok:
            continue
        digit = int(text)
        if target_digit and digit != target_digit:
            continue

        center_x = (points[0] + points[2] + points[4] + points[6]) // 4
        center_y = (points[1] + points[3] + points[5] + points[7]) // 4
        score_milli = max(0, min(1000, int(score * 1000.0 + 0.5)))
        candidate = {
            "digit": digit,
            "score": score,
            "score_milli": score_milli,
            "center_x": center_x,
            "center_y": center_y,
            "points": points,
        }
        if best is None or candidate["score"] > best["score"]:
            best = candidate

    if best is not None:
        draw_ocr_box(img, best["points"], image.COLOR_BLUE, thickness=4)
        img.draw_cross(
            best["center_x"],
            best["center_y"],
            image.COLOR_GREEN,
            size=6,
            thickness=2,
        )
    return best


def update_stability(state, best):
    if best is None:
        state["candidate_digit"] = 0
        state["candidate_count"] = 0
        if state["stable_digit"]:
            state["change_count"] += 1
            if state["change_count"] >= LOST_FRAME_COUNT:
                clear_stability(state)
        return

    digit = best["digit"]
    if state["stable_digit"] == digit:
        state["change_count"] = 0
        state["stable_score_milli"] = best["score_milli"]
        state["stable_x"] = best["center_x"]
        state["stable_y"] = best["center_y"]
    elif state["stable_digit"]:
        state["change_count"] += 1
        if state["change_count"] >= LOST_FRAME_COUNT:
            state["stable_digit"] = 0
            state["stable_score_milli"] = 0
            state["stable_x"] = -1
            state["stable_y"] = -1

    if state["candidate_digit"] == digit:
        state["candidate_count"] += 1
    else:
        state["candidate_digit"] = digit
        state["candidate_count"] = 1

    if state["candidate_count"] >= STABLE_FRAME_COUNT:
        state["stable_digit"] = digit
        state["stable_score_milli"] = best["score_milli"]
        state["stable_x"] = best["center_x"]
        state["stable_y"] = best["center_y"]
        state["change_count"] = 0


def transmit_result(serial, protocol, state, now_ms):
    if (serial is None or not state["uart_tx_enabled"] or
            now_ms - state["last_tx_ms"] < TX_PERIOD_MS):
        return

    state["last_tx_ms"] = now_ms
    if state["stable_digit"]:
        values = (
            state["stable_digit"],
            state["stable_score_milli"],
            state["stable_x"],
            state["stable_y"],
        )
    else:
        values = (0, 0, -1, -1)
    try:
        serial.write(protocol.encode(struct.pack("<iiii", *values)))
        state["tx_results"] += 1
        state["uart_ready"] = True
    except Exception as error:
        state["uart_ready"] = False
        state["uart_error"] = str(error)


def draw_status(img, state, command_protocol, fps):
    tx_text = "ON" if state["uart_tx_enabled"] else "OFF"
    target_text = str(state["target_digit"]) if state["target_digit"] else "ANY"
    errors = (
        command_protocol.bad_length_frames
        + command_protocol.bad_checksum_frames
        + command_protocol.bad_tail_frames
    )
    status_color = image.COLOR_GREEN
    img.draw_string(
        0,
        0,
        "OCR:RUN TX:{} T:{}".format(
            tx_text,
            target_text,
        ),
        status_color,
    )
    img.draw_string(
        0,
        22,
        "DIG:{} S:{} C:{},{}".format(
            state["stable_digit"],
            state["stable_score_milli"],
            state["stable_x"],
            state["stable_y"],
        ),
        status_color,
    )
    img.draw_string(
        0,
        44,
        "FPS:{:.1f} RAW:{} ERR:{}".format(
            fps,
            state["detected_objects"],
            errors,
        ),
        image.COLOR_RED,
    )
    img.draw_string(
        0,
        66,
        "{} UART:{} RX:{} TX:{}".format(
            DISPLAY_BUILD_ID,
            "OK" if state["uart_ready"] else "OFF",
            state["rx_commands"],
            state["tx_results"],
        ),
        image.COLOR_RED,
    )
    if state["detection_error"]:
        img.draw_string(0, 88, "OCR ERROR", image.COLOR_RED)
    elif state["detected_objects"] == 0:
        img.draw_string(0, 88, "NO BOX: CHECK FOCUS", image.COLOR_RED)


def main():
    if not os.path.exists(MODEL_PATH):
        raise RuntimeError("OCR model not found: {}".format(MODEL_PATH))

    command_protocol = SerialProtocol(
        expected_payload_length=PAYLOAD_LENGTH,
        max_payload_length=PAYLOAD_LENGTH,
    )
    result_protocol = SerialProtocol()

    print("Loading OCR model:", MODEL_PATH)
    ocr = nn.PP_OCR(MODEL_PATH)
    cam = camera.Camera(
        ocr.input_width(), ocr.input_height(), ocr.input_format()
    )
    disp = display.Display()

    try:
        image.load_font("ppocr", FONT_PATH, size=20)
        image.set_default_font("ppocr")
    except Exception as error:
        # Missing font must not stop digit detection or box drawing.
        print("OCR font warning:", error)

    serial = None
    uart_error = ""
    try:
        pinmap.set_pin_function(UART_RX_PIN, UART_RX_FUNCTION)
        pinmap.set_pin_function(UART_TX_PIN, UART_TX_FUNCTION)
        serial = uart.UART(UART_DEVICE, UART_BAUD)
        print(
            "UART ready:", DEVICE_ID, UART_DEVICE, UART_BAUD,
            "TX", UART_TX_PIN, "RX", UART_RX_PIN,
        )
    except Exception as error:
        # Local preview remains fully functional without the MSPM0 or UART.
        uart_error = str(error)
        print("UART disabled, local OCR continues:", uart_error)

    print(
        "OCR ready, input={}x{}, detect_th={}, box_th={}".format(
            ocr.input_width(),
            ocr.input_height(),
            OCR_DETECT_THRESHOLD,
            OCR_BOX_THRESHOLD,
        )
    )

    state = {
        "uart_tx_enabled": UART_TX_DEFAULT,
        "uart_ready": serial is not None,
        "uart_error": uart_error,
        "target_digit": 0,
        "candidate_digit": 0,
        "candidate_count": 0,
        "change_count": 0,
        "stable_digit": 0,
        "stable_score_milli": 0,
        "stable_x": -1,
        "stable_y": -1,
        "rx_commands": 0,
        "tx_results": 0,
        "detected_objects": 0,
        "detection_error": "",
        "last_command_sequence": 0,
        "last_tx_ms": time.ticks_ms(),
    }

    while not app.need_exit():
        now_ms = time.ticks_ms()
        process_commands(serial, command_protocol, state, now_ms)

        img = cam.read()
        try:
            objects = ocr.detect(
                img,
                thresh=OCR_DETECT_THRESHOLD,
                box_thresh=OCR_BOX_THRESHOLD,
            )
            state["detected_objects"] = len(objects)
            best = choose_best_digit(objects, state["target_digit"], img)
            update_stability(state, best)
            state["detection_error"] = ""
        except Exception as error:
            error_text = str(error)
            if error_text != state["detection_error"]:
                print("OCR detect error:", error_text)
            state["detection_error"] = error_text
            state["detected_objects"] = 0
            update_stability(state, None)

        transmit_result(serial, result_protocol, state, now_ms)
        draw_status(img, state, command_protocol, time.fps())
        disp.show(img)
        time.sleep_ms(1)


if __name__ == "__main__":
    main()
