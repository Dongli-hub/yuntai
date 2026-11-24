"""Host-side synthetic regression for the MaixCAM2 OpenCV vision port."""

import os
import runpy
import sys
import types

import cv2
import numpy as np


def _install_maix_stubs():
    state = {
        "clock_ms": 0,
        "reads": 0,
        "writes": [],
        "displayed": 0,
        "exit": False,
    }

    def ticks_ms():
        state["clock_ms"] += 2
        return state["clock_ms"]

    def need_exit():
        return state["exit"] or state["reads"] >= 8

    def set_exit_flag(value):
        state["exit"] = bool(value)

    class FakeCamera:
        def __init__(self, *_args, **_kwargs):
            pass

        def skip_frames(self, _count):
            return None

        def read(self):
            state["reads"] += 1
            return types.SimpleNamespace()

        def close(self):
            return None

    class FakeDisplay:
        def show(self, _image):
            state["displayed"] += 1

        def close(self):
            return None

    class FakeUART:
        def __init__(self, *_args, **_kwargs):
            pass

        def write(self, data):
            state["writes"].append(bytes(data))

        def close(self):
            return None

    class FakeKey:
        def __init__(self, callback):
            self.callback = callback
            self.long_press_ms = 2000
            state["key_callback"] = callback

        def long_press_time(self, value):
            self.long_press_ms = int(value)
            return self.long_press_ms

    maix = types.ModuleType("maix")
    maix.app = types.SimpleNamespace(
        need_exit=need_exit,
        set_exit_flag=set_exit_flag,
    )
    maix.camera = types.SimpleNamespace(Camera=FakeCamera)
    maix.display = types.SimpleNamespace(Display=FakeDisplay)
    maix.err = types.SimpleNamespace(check_raise=lambda *_args: None)
    maix.image = types.SimpleNamespace(
        Format=types.SimpleNamespace(FMT_BGR888=1),
        image2cv=lambda _img, **_kwargs: _build_target_image(),
        cv2image=lambda img, **_kwargs: img,
    )
    maix.key = types.SimpleNamespace(
        Keys=types.SimpleNamespace(KEY_OK=0x160),
        State=types.SimpleNamespace(
            KEY_RELEASED=0,
            KEY_PRESSED=1,
            KEY_LONG_PRESSED=2,
        ),
        Key=FakeKey,
    )
    maix.pinmap = types.SimpleNamespace(
        get_pin_functions=lambda pin: {
            "A30": ["UART1_TX"],
            "A31": ["UART1_RX"],
        }.get(pin, []),
        get_pins=lambda: ["A30", "A31"],
        set_pin_function=lambda *_args: 0,
    )
    maix.sys = types.SimpleNamespace(device_id=lambda: "maixcam2")
    maix.time = types.SimpleNamespace(
        ticks_ms=ticks_ms,
        ticks_diff=lambda last, now=-1: (
            (ticks_ms() if now < 0 else now) - last
        ),
        sleep_ms=lambda ms: state.__setitem__(
            "clock_ms", state["clock_ms"] + int(ms)
        ),
    )
    maix.uart = types.SimpleNamespace(UART=FakeUART)
    sys.modules["maix"] = maix
    return state


def _build_target_image():
    image = np.full((480, 640, 3), 45, dtype=np.uint8)
    outer = np.array([
        [160, 120],
        [490, 108],
        [505, 365],
        [148, 382],
    ], dtype=np.int32)
    inner = np.array([
        [181, 142],
        [470, 132],
        [483, 345],
        [169, 360],
    ], dtype=np.int32)
    cv2.fillConvexPoly(image, outer, (15, 15, 15))
    # Paper intentionally enters the white LAB band, so the regression follows
    # the Top-Hat path instead of the simpler isolated-LAB-component path.
    cv2.fillConvexPoly(image, inner, (240, 240, 240))
    cv2.circle(image, (327, 249), 5, (255, 255, 255), -1)
    return image


def main():
    stub_state = _install_maix_stubs()
    module_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "main.py")
    )
    vision = runpy.run_path(module_path, run_name="maixcam2_vision_selftest")
    vision["maixcam2_main"].__globals__["ensure_dir"] = lambda _path: None

    bgr = _build_target_image()
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    diagnostics = vision["new_frame_diagnostics"]("search")
    profile = {
        "level": "selftest",
        "mean": 120,
        "min": 40,
        "max": 235,
        "spread": 195,
        "canny_low": 55,
        "canny_high": 160,
        "white_threshold": 150,
    }
    candidates = vision["detect_candidates"](
        gray,
        profile,
        "search",
        diagnostics,
        None,
        None,
        0,
        None,
        None,
    )
    best = vision["select_best_candidate"](
        candidates,
        "SEARCH",
        None,
        diagnostics,
        None,
    )

    print("candidates:", len(candidates))
    print("raw rectangles:", diagnostics["opencv_raw"])
    print("detected candidates:", diagnostics["opencv_count"])
    if best is None:
        raise RuntimeError("synthetic target was not detected")
    print(
        "best: layer={} center=({:.1f},{:.1f}) size={:.1f}x{:.1f} "
        "distance={:.3f}m".format(
            best["layer"],
            best["cx"],
            best["cy"],
            best["w"],
            best["h"],
            best["distance_m"],
        )
    )

    target = dict(best)
    pose_estimator = vision["TargetRangeEstimator"]()
    if not vision["update_target_pose_range"](
        target,
        pose_estimator,
        diagnostics,
    ):
        raise RuntimeError("synthetic target pose failed")
    print(
        "pose range: {:.3f}m reprojection={:.2f}px refined={}".format(
            target["distance_m"],
            target["pose_reprojection_px"],
            target["pose_range_refined"],
        )
    )
    laser_point, laser_status = vision["_find_live_laser_spot"](
        bgr,
        target,
    )
    if laser_point is None:
        raise RuntimeError("synthetic laser spot was not detected")
    print(
        "laser: status={} center=({:.1f},{:.1f}) pixels={} source={}".format(
            laser_status,
            laser_point["cx"],
            laser_point["cy"],
            laser_point["pixels"],
            laser_point["source"],
        )
    )

    selected, reason = vision["_select_live_laser_spot"](
        [
            {
                "cx": 327.0,
                "cy": 249.0,
                "w": 3,
                "h": 2,
                "pixels": 6,
                "density": 1.0,
                "source": "white",
            },
            {
                "cx": 327.0,
                "cy": 229.0,
                "w": 2,
                "h": 2,
                "pixels": 4,
                "density": 1.0,
                "source": "white",
            },
        ],
        target["corners"],
        previous_center=(327.0, 249.0),
    )
    if selected is None or abs(selected["cy"] - 249.0) > 0.1:
        raise RuntimeError("laser continuity selected the wrong blob")
    print("continuity: reason={} selected_y={:.1f}".format(
        reason,
        selected["cy"],
    ))

    gimbal_error = vision["calculate_gimbal_error"](target, laser_point)
    frame = vision["build_vision_frame"](
        gimbal_error["yaw_deg"],
        gimbal_error["pitch_deg"],
        target,
        laser_point,
        image_age_ms=24.0,
        geometry_state=12,
        target_w=target["w"],
        target_h=target["h"],
        target_layer=2,
        pose_range_ms=4.0,
        distance_source=1,
    ).strip()
    body, checksum = frame.rsplit("*", 1)
    calculated = 0
    for char in body:
        calculated ^= ord(char)
    if calculated != int(checksum, 16):
        raise RuntimeError("serial XOR mismatch")
    print(
        "frame: fields={} xor_ok=true gimbal=({:+.3f},{:+.3f})".format(
            len(body.split(",")),
            gimbal_error["yaw_deg"],
            gimbal_error["pitch_deg"],
        )
    )

    maix = sys.modules["maix"]
    key_handler = vision["AimKeyHandler"]()
    key_handler.on_key(
        maix.key.Keys.KEY_OK,
        maix.key.State.KEY_PRESSED,
    )
    key_handler.on_key(
        maix.key.Keys.KEY_OK,
        maix.key.State.KEY_RELEASED,
    )
    if not key_handler.take_snapshot_request():
        raise RuntimeError("short press did not request snapshot")
    key_handler.on_key(
        maix.key.Keys.KEY_OK,
        maix.key.State.KEY_PRESSED,
    )
    key_handler.on_key(
        maix.key.Keys.KEY_OK,
        maix.key.State.KEY_LONG_PRESSED,
    )
    if not stub_state["exit"]:
        raise RuntimeError("long press did not request launcher exit")
    if key_handler.take_snapshot_request():
        raise RuntimeError("long press incorrectly requested snapshot")
    stub_state["exit"] = False

    output_path = os.path.join(
        os.path.dirname(__file__),
        "selftest_output.jpg",
    )
    overlay = bgr.copy()
    vision["draw_candidate"](
        overlay,
        target,
        True,
        color=(0, 255, 0),
    )
    vision["draw_laser_prediction"](overlay, laser_point)
    cv2.imwrite(output_path, overlay)
    print("output:", output_path)

    vision["maixcam2_main"]()
    if not stub_state["writes"]:
        raise RuntimeError("runtime smoke test produced no UART frame")
    valid_frames = [
        frame for frame in stub_state["writes"]
        if not frame.startswith(b"404,404")
    ]
    if not valid_frames:
        raise RuntimeError("runtime smoke test never reached a valid frame")
    print(
        "runtime: frames={} displayed={} uart_frames={} valid_uart={}".format(
            stub_state["reads"],
            stub_state["displayed"],
            len(stub_state["writes"]),
            len(valid_frames),
        )
    )


if __name__ == "__main__":
    main()
