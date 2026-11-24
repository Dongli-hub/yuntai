"""MaixCAM2 aiming-camera bring-up.

This stage intentionally does not run the target detector yet. It validates:
1. MaixPy camera capture and display.
2. UART1 at 115200 8N1 with the existing 18-field ASCII/XOR protocol.
3. Bidirectional UART traffic with the unchanged H723 USART1 link.
4. Button-triggered snapshot storage and basic timing statistics.

The production detector will be added only after this bring-up passes on the
real device. The original k230_aim/ implementation is intentionally untouched.
"""

import os
from datetime import datetime

from maix import app, camera, display, err, image, key, pinmap, sys, time, uart


VERSION = "v0.1.1-maixcam2-bringup"
STAGE = "stage-1-camera-display-uart"

# The production vision path uses 640x480. Keep this unchanged during bring-up
# so the measured FPS and image orientation can be compared with K230 later.
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 60
CAMERA_BUFFER_NUM = 1
DISPLAY_ENABLED = True

# Existing H723 link parameters. H723 USART1 remains unchanged.
UART_DEVICE = "/dev/ttyS1"
UART_BAUDRATE = 115200
UART_TX_PERIOD_MS = 100

# "lost" is the safe default: the H723 receives valid protocol frames, but
# treats vision as unavailable and remains/returns to stabilization.
# "center" sends a valid centered test target and should only be used after
# confirming that the gimbal can move safely.
UART_TEST_MODE = "lost"

# Empty strings select the verified board defaults:
# - MaixCAM2: UART1 = A30(TX), A31(RX)
# - classic MaixCAM / MaixCAM-Pro: UART1 = A19(TX), A18(RX)
# Unknown board IDs fall back to searching UART1_TX / UART1_RX in pinmap.
UART1_TX_PIN = ""
UART1_RX_PIN = ""

SNAPSHOT_DIR = "/root/maixcam2_aim/snapshots"
KEY_DEBOUNCE_MS = 500
STATS_PERIOD_MS = 1000


def _xor_checksum(body):
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    return checksum


def _seal_vision_frame(body):
    return "{}*{:02X}\n".format(body, _xor_checksum(body))


def _build_lost_frame(reason_code=1, image_age_ms=0.0):
    age_s = max(0.0, min(1.0, float(image_age_ms) / 1000.0))
    body = "{},{},{},{:.2f},0,0,0,0,0,0,0,0,0,0,0,0,0,0".format(
        404,
        404,
        max(0, min(9, int(reason_code))),
        age_s,
    )
    return _seal_vision_frame(body)


def _build_center_test_frame(image_age_ms=0.0):
    age_s = max(0.0, min(1.0, float(image_age_ms) / 1000.0))
    body = (
        "0.00,0.00,320.00,240.00,320.00,240.00,1.00,"
        "0.0,0.0,{:.2f},12,0.00,0,100.00,75.00,2.00,0.0,1"
    ).format(age_s)
    return _seal_vision_frame(body)


def _build_test_frame(image_age_ms=0.0):
    if UART_TEST_MODE == "center":
        return _build_center_test_frame(image_age_ms)
    return _build_lost_frame(1, image_age_ms)


def _find_pin_for_function(function_name):
    try:
        pins = pinmap.get_pins()
    except Exception as exc:
        print("pinmap.get_pins() failed:", exc)
        return ""

    for pin in pins:
        try:
            functions = pinmap.get_pin_functions(pin)
        except Exception:
            continue
        if function_name in functions:
            return pin
    return ""


def _pin_supports(pin, function_name):
    try:
        return function_name in pinmap.get_pin_functions(pin)
    except Exception:
        return False


def _resolve_uart1_pins():
    tx_pin = UART1_TX_PIN
    rx_pin = UART1_RX_PIN

    if not tx_pin and not rx_pin:
        # Query the actual board instead of relying only on sys.device_id().
        # MaixCAM2 UART1 is A30/A31; classic MaixCAM is A19/A18.
        for candidate_tx, candidate_rx in (("A30", "A31"), ("A19", "A18")):
            if (
                _pin_supports(candidate_tx, "UART1_TX")
                and _pin_supports(candidate_rx, "UART1_RX")
            ):
                tx_pin = candidate_tx
                rx_pin = candidate_rx
                break

    if not tx_pin:
        tx_pin = _find_pin_for_function("UART1_TX")
    if not rx_pin:
        rx_pin = _find_pin_for_function("UART1_RX")

    if not tx_pin or not rx_pin:
        raise RuntimeError(
            "UART1 pins were not found; inspect pinmap.get_pins() on the device "
            "and fill UART1_TX_PIN / UART1_RX_PIN"
        )
    return tx_pin, rx_pin


def _configure_uart1():
    tx_pin, rx_pin = _resolve_uart1_pins()
    err.check_raise(
        pinmap.set_pin_function(tx_pin, "UART1_TX"),
        "failed to map {} to UART1_TX".format(tx_pin),
    )
    err.check_raise(
        pinmap.set_pin_function(rx_pin, "UART1_RX"),
        "failed to map {} to UART1_RX".format(rx_pin),
    )

    devices = []
    try:
        devices = uart.list_devices()
    except Exception as exc:
        print("uart.list_devices() failed:", exc)

    print("UART devices:", devices)
    if devices and UART_DEVICE not in devices:
        raise RuntimeError(
            "{} is unavailable; do not silently fall back to another UART"
            .format(UART_DEVICE)
        )

    serial = uart.UART(UART_DEVICE, UART_BAUDRATE)
    return serial, tx_pin, rx_pin


class KeySnapshot(object):
    def __init__(self):
        self.request_ms = 0
        self.key_id = 0
        self.state = 0
        self._key = None

    def start(self):
        self._key = key.Key(self.on_key)

    def on_key(self, key_id, state):
        # Key state naming differs slightly between MaixPy releases. React only
        # to the documented pressed state when available, with a debounce in
        # the main loop as a second guard.
        pressed_state = getattr(getattr(key, "State", object), "KEY_PRESSED", 1)
        if state == pressed_state:
            self.request_ms = time.ticks_ms()
            self.key_id = key_id
            self.state = state


def _ensure_snapshot_dir():
    try:
        os.makedirs(SNAPSHOT_DIR)
    except OSError:
        if not os.path.isdir(SNAPSHOT_DIR):
            raise


def _save_snapshot(img):
    _ensure_snapshot_dir()
    filename = "maixcam2_{}.jpg".format(
        datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    )
    path = os.path.join(SNAPSHOT_DIR, filename)
    img.save(path)
    return path


def _draw_status(img, lines):
    y = 8
    img.draw_rect(4, 4, 520, 132, image.Color.from_rgb(0, 0, 0), thickness=-1)
    for text in lines:
        img.draw_string(10, y, text, image.COLOR_WHITE, scale=1.0)
        y += 20


def _describe_environment():
    device_id = "unknown"
    try:
        device_id = sys.device_id()
    except Exception:
        pass
    print("version:", VERSION)
    print("stage:", STAGE)
    print("device_id:", device_id)
    print("maixpy:", getattr(sys, "version", "not exposed"))


def main():
    _describe_environment()
    _ensure_snapshot_dir()

    serial, tx_pin, rx_pin = _configure_uart1()
    print(
        "UART1 ready: {} 115200 8N1, TX={}, RX={}".format(
            UART_DEVICE, tx_pin, rx_pin
        )
    )

    try:
        cam = camera.Camera(
            CAMERA_WIDTH,
            CAMERA_HEIGHT,
            image.Format.FMT_RGB888,
            fps=CAMERA_FPS,
            buff_num=CAMERA_BUFFER_NUM,
        )
    except TypeError:
        # Older MaixPy releases may not accept buff_num in the constructor.
        cam = camera.Camera(
            CAMERA_WIDTH,
            CAMERA_HEIGHT,
            image.Format.FMT_RGB888,
            fps=CAMERA_FPS,
        )

    cam.skip_frames(20)
    disp = display.Display() if DISPLAY_ENABLED else None

    snapshot = KeySnapshot()
    try:
        snapshot.start()
    except Exception as exc:
        print("key snapshot disabled:", exc)

    frame_count = 0
    fps = 0.0
    fps_frames = 0
    fps_start_ms = time.ticks_ms()
    stats_start_ms = fps_start_ms
    last_tx_ms = 0
    last_key_save_ms = 0
    tx_frames = 0
    rx_bytes = 0
    last_read_ms = 0
    last_saved_path = "-"
    last_tx_text = "-"

    print("bring-up running; UART test mode:", UART_TEST_MODE)
    print("press the MaixCAM OK/user key to save a snapshot")

    try:
        while not app.need_exit():
            loop_ms = time.ticks_ms()

            try:
                frame = cam.read()
            except Exception as exc:
                print("camera read failed:", exc)
                time.sleep_ms(5)
                continue

            # maix.time.ticks_diff(last, now) uses the opposite argument order
            # from CanMV's ticks_diff(now, last). MaixCAM2 is Linux and
            # ticks_ms() is a monotonic uint64, so direct subtraction is both
            # clearer and safe.
            read_ms = time.ticks_ms() - loop_ms
            frame_count += 1
            fps_frames += 1

            # Save the clean camera frame before drawing the diagnostic overlay.
            if (
                snapshot.request_ms
                and snapshot.request_ms != last_key_save_ms
                and loop_ms - last_key_save_ms >= KEY_DEBOUNCE_MS
            ):
                last_key_save_ms = snapshot.request_ms
                try:
                    last_saved_path = _save_snapshot(frame)
                    print("snapshot saved:", last_saved_path)
                except Exception as exc:
                    print("snapshot failed:", exc)

            now_ms = time.ticks_ms()
            if now_ms - last_tx_ms >= UART_TX_PERIOD_MS:
                last_tx_ms = now_ms
                frame_age_ms = now_ms - loop_ms
                last_tx_text = _build_test_frame(frame_age_ms)
                try:
                    serial.write(last_tx_text.encode())
                    tx_frames += 1
                except Exception as exc:
                    print("uart write failed:", exc)

            try:
                rx_data = serial.read()
                if rx_data:
                    rx_bytes += len(rx_data)
                    last_read_ms = now_ms
            except Exception as exc:
                print("uart read failed:", exc)

            if now_ms - fps_start_ms >= 1000:
                elapsed = max(1, now_ms - fps_start_ms)
                fps = fps_frames * 1000.0 / elapsed
                fps_frames = 0
                fps_start_ms = now_ms

            if now_ms - stats_start_ms >= STATS_PERIOD_MS:
                stats_start_ms = now_ms
                print(
                    "frame={} fps={:.1f} read={}ms tx={} rx={}B "
                    "last_rx_age={}ms saved={}".format(
                        frame_count,
                        fps,
                        read_ms,
                        tx_frames,
                        rx_bytes,
                        (
                            now_ms - last_read_ms
                            if last_read_ms
                            else -1
                        ),
                        last_saved_path,
                    )
                )

            if disp is not None:
                _draw_status(
                    frame,
                    (
                        "{}  {}".format(VERSION, STAGE),
                        "{}x{}  fps {:.1f}  read {}ms".format(
                            frame.width(),
                            frame.height(),
                            fps,
                            read_ms,
                        ),
                        "UART1 {}  TX:{}  RX:{}B".format(
                            UART_DEVICE,
                            tx_frames,
                            rx_bytes,
                        ),
                        "mode:{}  OK=snapshot  {}x{}".format(
                            UART_TEST_MODE,
                            CAMERA_WIDTH,
                            CAMERA_HEIGHT,
                        ),
                        "last frame: {}".format(
                            last_tx_text.strip() if last_tx_text else "-"
                        ),
                        "saved: {}".format(os.path.basename(last_saved_path)),
                    ),
                )
                disp.show(frame)

            # Release the GIL so key callbacks and system events stay
            # responsive while camera capture continues at its configured FPS.
            time.sleep_ms(1)
    finally:
        try:
            serial.write(_build_lost_frame(1, 0).encode())
        except Exception:
            pass
        try:
            serial.close()
        except Exception:
            pass
        print("MaixCAM2 bring-up stopped")


if __name__ == "__main__":
    main()
