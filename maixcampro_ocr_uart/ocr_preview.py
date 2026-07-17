"""Standalone MaixCAM PP-OCR preview with no UART or MSPM0 dependency.

Run this file first during camera setup.  Every OCR object is boxed in red; a
recognised digit 1-8 is boxed in green and printed with its confidence score.
"""

from maix import app, camera, display, image, nn, time
import os


MODEL_PATH = "/root/models/pp_ocr.mud"
FONT_PATH = "/maixapp/share/font/ppocr_keys_v1.ttf"
DETECT_THRESHOLD = 0.25
BOX_THRESHOLD = 0.45
MIN_DIGIT_SCORE = 0.60
PRINT_PERIOD_MS = 500


def normalize_digit(text):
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


def draw_object(img, obj):
    points = obj.box.to_list()
    if len(points) < 8:
        return None

    text = normalize_digit(obj.char_str())
    score = float(obj.score)
    accepted = text in tuple("12345678") and score >= MIN_DIGIT_SCORE
    color = image.COLOR_GREEN if accepted else image.COLOR_RED
    x_values = points[0::2]
    y_values = points[1::2]
    x_min = max(0, min(x_values))
    y_min = max(0, min(y_values))
    width = max(1, max(x_values) - x_min)
    height = max(1, max(y_values) - y_min)

    # Match the official MaixPy OCR example, plus a clear rectangular outline.
    img.draw_keypoints(
        points, color, size=4, thickness=1, line_thickness=2
    )
    img.draw_rect(x_min, y_min, width, height, color, thickness=3)
    img.draw_string(
        x_min,
        max(0, y_min - 22),
        "{} {:.2f}".format(text if text else "?", score),
        color,
    )
    return text, score, x_min + width // 2, y_min + height // 2


def main():
    if not os.path.exists(MODEL_PATH):
        raise RuntimeError("OCR model not found: {}".format(MODEL_PATH))

    print("Loading standalone OCR preview")
    ocr = nn.PP_OCR(MODEL_PATH)
    cam = camera.Camera(
        ocr.input_width(), ocr.input_height(), ocr.input_format()
    )
    disp = display.Display()

    try:
        image.load_font("ppocr", FONT_PATH, size=20)
        image.set_default_font("ppocr")
    except Exception as error:
        print("Font warning:", error)

    print(
        "OCR input={}x{}, detect_th={}, box_th={}".format(
            ocr.input_width(),
            ocr.input_height(),
            DETECT_THRESHOLD,
            BOX_THRESHOLD,
        )
    )
    last_print_ms = time.ticks_ms() - PRINT_PERIOD_MS

    while not app.need_exit():
        now_ms = time.ticks_ms()
        img = cam.read()
        objects = ocr.detect(
            img,
            thresh=DETECT_THRESHOLD,
            box_thresh=BOX_THRESHOLD,
        )
        results = []
        for obj in objects:
            result = draw_object(img, obj)
            if result is not None:
                results.append(result)

        img.draw_string(
            0,
            0,
            "OCR PREVIEW RAW:{} FPS:{:.1f}".format(
                len(objects), time.fps()
            ),
            image.COLOR_BLUE,
        )
        if not objects:
            img.draw_string(
                0, 24, "NO BOX: CHECK MODEL/FOCUS", image.COLOR_RED
            )

        if now_ms - last_print_ms >= PRINT_PERIOD_MS:
            last_print_ms = now_ms
            print("objects:", results)

        disp.show(img)
        time.sleep_ms(1)


if __name__ == "__main__":
    main()
