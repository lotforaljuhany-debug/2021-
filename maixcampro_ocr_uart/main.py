"""MaixCAM Pro PP-OCR digit recognition with bidirectional MSPM0 UART."""

from maix import app, camera, display, image, nn, pinmap, time, uart
import struct

from serial_protocol import SerialProtocol


MODEL_PATH = "/root/models/pp_ocr.mud"
FONT_PATH = "/maixapp/share/font/ppocr_keys_v1.ttf"
UART_DEVICE = "/dev/ttyS1"
UART_BAUD = 115200
PAYLOAD_LENGTH = 16
TX_PERIOD_MS = 100
STABLE_FRAME_COUNT = 3
LOST_FRAME_COUNT = 3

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
            state["enabled"] = True
            state["last_tx_ms"] = now_ms - TX_PERIOD_MS
        elif command_id == CMD_DISABLE:
            state["enabled"] = False
            clear_stability(state)
        elif command_id == CMD_RESET:
            state["target_digit"] = 0
            clear_stability(state)
        elif command_id == CMD_SET_TARGET and 1 <= arg0 <= 8:
            state["target_digit"] = arg0
            clear_stability(state)


def choose_best_digit(objects, target_digit, img):
    best = None
    for obj in objects:
        text = obj.char_str()
        points = obj.box.to_list()
        score = float(obj.score)
        img.draw_keypoints(points, image.COLOR_RED, 4, -1, 1)
        img.draw_string(
            obj.box.x4,
            obj.box.y4 + 4,
            "{} {:.3f}".format(text, score),
            image.COLOR_BLUE,
        )

        if text not in ("1", "2", "3", "4", "5", "6", "7", "8"):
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
        img.draw_keypoints(best["points"], image.COLOR_GREEN, 6, -1, 1)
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
    if not state["enabled"] or now_ms - state["last_tx_ms"] < TX_PERIOD_MS:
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
    serial.write(protocol.encode(struct.pack("<iiii", *values)))
    state["tx_results"] += 1


def draw_status(img, state, command_protocol, fps):
    enabled_text = "ON" if state["enabled"] else "OFF"
    target_text = str(state["target_digit"]) if state["target_digit"] else "ANY"
    errors = (
        command_protocol.bad_length_frames
        + command_protocol.bad_checksum_frames
        + command_protocol.bad_tail_frames
    )
    status_color = image.COLOR_GREEN if state["enabled"] else image.COLOR_RED
    img.draw_string(
        0,
        0,
        "UART:{} T:{} RX:{} TX:{}".format(
            enabled_text,
            target_text,
            state["rx_commands"],
            state["tx_results"],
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
        "FPS:{:.1f} ERR:{}".format(fps, errors),
        image.COLOR_RED,
    )


def main():
    pinmap.set_pin_function("A18", "UART1_RX")
    pinmap.set_pin_function("A19", "UART1_TX")

    serial = uart.UART(UART_DEVICE, UART_BAUD)
    command_protocol = SerialProtocol(
        expected_payload_length=PAYLOAD_LENGTH,
        max_payload_length=PAYLOAD_LENGTH,
    )
    result_protocol = SerialProtocol()

    ocr = nn.PP_OCR(MODEL_PATH)
    cam = camera.Camera(
        ocr.input_width(), ocr.input_height(), ocr.input_format()
    )
    disp = display.Display()
    image.load_font("ppocr", FONT_PATH, size=20)
    image.set_default_font("ppocr")

    state = {
        "enabled": False,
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
        "last_command_sequence": 0,
        "last_tx_ms": time.ticks_ms(),
    }

    while not app.need_exit():
        now_ms = time.ticks_ms()
        process_commands(serial, command_protocol, state, now_ms)

        img = cam.read()
        if state["enabled"]:
            objects = ocr.detect(img)
            best = choose_best_digit(objects, state["target_digit"], img)
            update_stability(state, best)

        transmit_result(serial, result_protocol, state, now_ms)
        draw_status(img, state, command_protocol, time.fps())
        disp.show(img)
        time.sleep_ms(1)


if __name__ == "__main__":
    main()

