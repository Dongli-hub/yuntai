"""Host-side synthetic regression for the MaixCAM2 OpenCV vision port."""

import os
import json
import runpy
import sys
import tempfile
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
    cv2.fillConvexPoly(image, inner, (235, 235, 235))
    cv2.circle(image, (327, 249), 5, (200, 170, 190), -1)
    cv2.circle(image, (327, 249), 2, (255, 255, 255), -1)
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
    if diagnostics.get("white_region_fallback", 0) != 0:
        raise RuntimeError(
            "white-region fallback ran while normal Canny was valid"
        )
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

    fallback_diagnostics = vision["new_frame_diagnostics"]("track")
    fallback_candidates = vision["detect_candidates"](
        gray,
        profile,
        "track",
        fallback_diagnostics,
        (0, 0, 100, 100),
        0,
        0,
        best,
        None,
    )
    if not fallback_candidates:
        raise RuntimeError("tracking full-frame fallback found no target")
    if fallback_diagnostics.get("track_full_fallback", 0) < 1:
        raise RuntimeError("tracking full-frame fallback was not exercised")
    print(
        "track fallback: candidates={} hits={}".format(
            len(fallback_candidates),
            fallback_diagnostics.get("track_full_fallback", 0),
        )
    )

    white_diagnostics = vision["new_frame_diagnostics"]("track")
    white_candidates = vision["detect_with_white_region"](
        gray,
        profile,
        white_diagnostics,
        None,
        vision["TRACK_MIN_WHITE_RATIO"],
        [],
    )
    if not white_candidates:
        raise RuntimeError("white-region inner-frame fallback found no target")
    if not any(candidate.get("inner") for candidate in white_candidates):
        raise RuntimeError("white-region fallback did not recover inner frame")
    print(
        "white-region fallback: candidates={} raw={}".format(
            len(white_candidates),
            white_diagnostics.get("white_region_raw", 0),
        )
    )

    detect_globals = vision["detect_candidates"].__globals__
    original_detect_with_opencv = detect_globals["detect_with_opencv"]
    detect_globals["detect_with_opencv"] = (
        lambda *_args, **_kwargs: []
    )
    try:
        for mode in vision["TRACKER_DETECTION_MODES"]:
            mode_diagnostics = vision["new_frame_diagnostics"](mode)
            mode_candidates = vision["detect_candidates"](
                gray,
                profile,
                mode,
                mode_diagnostics,
                None,
                None,
                0,
                best if mode == "track" else None,
                [],
            )
            if not mode_candidates:
                raise RuntimeError(
                    "white-region fallback found no target in mode " + mode
                )
            if mode_diagnostics.get("white_region_fallback", 0) != 1:
                raise RuntimeError(
                    "white-region fallback did not run in mode " + mode
                )
            if mode_diagnostics.get("white_region_count", 0) < 1:
                raise RuntimeError(
                    "white-region fallback produced no candidate in mode "
                    + mode
                )
            print(
                "white-region mode {}: candidates={}".format(
                    mode,
                    len(mode_candidates),
                )
            )
    finally:
        detect_globals["detect_with_opencv"] = original_detect_with_opencv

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

    diagnostic_reason = vision["route_diagnostic_reason"]
    if diagnostic_reason(
        0,
        0,
        0,
        0,
    ) is not None:
        raise RuntimeError("route diagnostic accepted normal frame")
    rectangle_reason = diagnostic_reason(
        0,
        0,
        1,
        0,
    )
    if not str(rectangle_reason).startswith("rectangle_miss:"):
        raise RuntimeError("route diagnostic rejected one-frame rectangle loss")
    candidate_reason = diagnostic_reason(
        3,
        0,
        0,
        1,
    )
    if not str(candidate_reason).startswith("candidate_miss:"):
        raise RuntimeError("route diagnostic rejected one-frame candidate loss")

    should_capture = vision["should_capture_route_diagnostic"]
    if not should_capture(
        True, True, rectangle_reason, 2000, 0
    ):
        raise RuntimeError("route capture rejected rectangle loss")
    if should_capture(True, True, None, 2000, 0):
        raise RuntimeError("route capture accepted missing anomaly")
    if should_capture(True, False, rectangle_reason, 2000, 0):
        raise RuntimeError("route capture accepted disarmed state")
    if should_capture(
        True, True, rectangle_reason, 1000, 0
    ):
        raise RuntimeError("route capture ignored cooldown")

    diagnostic_globals = vision["save_route_diagnostic"].__globals__
    original_diagnostic_root = diagnostic_globals[
        "ROUTE_DIAGNOSTICS_ROOT"
    ]
    original_ensure_dir = diagnostic_globals["ensure_dir"]
    diagnostic_diagnostics = vision["new_frame_diagnostics"]("track")
    diagnostic_diagnostics["lost_reason"] = "no_candidate"
    diagnostic_tracker = vision["TargetTracker"]()
    diagnostic_tracker.last = dict(target)
    with tempfile.TemporaryDirectory() as temporary_root:
        diagnostic_globals["ROUTE_DIAGNOSTICS_ROOT"] = temporary_root
        diagnostic_globals["ensure_dir"] = (
            lambda path: os.makedirs(path, exist_ok=True)
        )
        try:
            event_dir = vision["save_route_diagnostic"](
                bgr,
                gray,
                [tuple(target["corners"])],
                [],
                diagnostic_diagnostics,
                profile,
                (100, 100, 300, 250),
                diagnostic_tracker,
                "track",
                1234,
                {"x": 327.0, "y": 249.0},
                "hold:11:test",
                rectangle_reason,
                0,
                1,
                0,
                11,
            )
            expected_files = {
                "raw.jpg",
                "canny.jpg",
                "debug.jpg",
                "diagnostics.json",
            }
            actual_files = set(os.listdir(event_dir))
            if actual_files != expected_files:
                raise RuntimeError(
                    "near-loss diagnostic files mismatch: {}".format(
                        sorted(actual_files)
                    )
                )
            with open(
                os.path.join(event_dir, "diagnostics.json"),
                "r",
                encoding="utf-8",
            ) as stream:
                saved_diagnostic = json.load(stream)
            if saved_diagnostic["candidate_count"] != 0:
                raise RuntimeError("route diagnostic JSON mismatch")
            if saved_diagnostic["anomaly_reason"] != rectangle_reason:
                raise RuntimeError("route diagnostic reason mismatch")
        finally:
            diagnostic_globals["ROUTE_DIAGNOSTICS_ROOT"] = (
                original_diagnostic_root
            )
            diagnostic_globals["ensure_dir"] = original_ensure_dir
    print("route diagnostic: raw/canny/debug/json saved")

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
    if vision["DISPLAY_ENABLED"]:
        raise RuntimeError("production preview should be disabled")

    far_target = dict(target)
    far_target["distance_m"] = 1.40
    far_halo_bgr = bgr.copy()
    halo_color = (220, 180, 230)
    cv2.circle(far_halo_bgr, (327, 249), 7, halo_color, -1)
    for dx, dy in (
        (-5, -3),
        (5, -2),
        (-4, 4),
        (4, 5),
        (0, -6),
    ):
        far_halo_bgr[247 + dy:249 + dy, 325 + dx:327 + dx] = halo_color

    far_halo_point, far_halo_status = vision["_find_live_laser_spot"](
        far_halo_bgr,
        far_target,
    )
    if (
        far_halo_point is None
        or far_halo_point.get("source") != "pink_cluster"
        or abs(far_halo_point["cx"] - 327.0) > 5.0
        or abs(far_halo_point["cy"] - 249.0) > 5.0
    ):
        raise RuntimeError(
            "fragmented pink-cluster detection failed: {} {}".format(
                far_halo_point,
                far_halo_status,
            )
        )
    print(
        "pink cluster: center=({:.1f},{:.1f}) pixels={}".format(
            far_halo_point["cx"],
            far_halo_point["cy"],
            far_halo_point["pixels"],
        )
    )

    near_target = dict(target)
    near_target["distance_m"] = 0.52
    near_halo_point, near_halo_status = vision["_find_live_laser_spot"](
        far_halo_bgr,
        near_target,
    )
    if (
        near_halo_point is None
        or near_halo_point.get("source") != "pink_cluster"
        or abs(near_halo_point["cx"] - far_halo_point["cx"]) > 0.1
        or abs(near_halo_point["cy"] - far_halo_point["cy"]) > 0.1
    ):
        raise RuntimeError(
            "unified pink cluster changed with distance: {}".format(
                near_halo_status
            )
        )
    print("pink cluster: identical near/far detection path")

    core_mask = np.zeros((30, 30), dtype=np.uint8)
    core_mask[13:16, 13:16] = 255
    halo_mask = np.zeros((30, 30), dtype=np.uint8)
    halo_mask[12, 10:13] = 255
    laser_mask = cv2.bitwise_or(core_mask, halo_mask)
    laser_map = np.zeros((30, 30), dtype=np.uint8)
    laser_map[13:16, 13:16] = 250
    laser_map[12, 10:13] = 190
    core_blobs = vision["_laser_cluster_blobs_from_masks"](
        laser_mask,
        core_mask,
        0,
        0,
        vision["LIVE_LASER_CLUSTER_RADIUS_PX"],
        luma_map=laser_map,
    )
    if len(core_blobs) != 1:
        raise RuntimeError(
            "fragmented halo created independent laser candidates"
        )
    if (
        core_blobs[0]["core_pixels"] != 9
        or core_blobs[0]["source"] != "white_core"
    ):
        raise RuntimeError("white-core candidate support mismatch")
    print(
        "laser core source: blobs={} pixels={} core={}".format(
            len(core_blobs),
            core_blobs[0]["pixels"],
            core_blobs[0]["core_pixels"],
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
                "luma_peak": 250.0,
                "source": "white_core",
            },
            {
                "cx": 327.0,
                "cy": 229.0,
                "w": 3,
                "h": 2,
                "pixels": 6,
                "density": 1.0,
                "luma_peak": 250.0,
                "source": "white_core",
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

    tiny, tiny_reason = vision["_select_live_laser_spot"](
        [
            {
                "cx": 327.0,
                "cy": 249.0,
                "w": 2,
                "h": 1,
                "pixels": 2,
                "density": 1.0,
                "luma_peak": 250.0,
                "source": "pink_cluster",
            },
        ],
        target["corners"],
    )
    if tiny is not None or tiny_reason != "pixels":
        raise RuntimeError(
            "two-pixel halo fragment was not rejected: " + tiny_reason
        )
    print("tiny laser: rejected pixels=2")

    border_x, border_y = target["corners"][0]
    border_spot, border_reason = vision["_select_live_laser_spot"](
        [
            {
                "cx": border_x,
                "cy": border_y,
                "w": 3,
                "h": 2,
                "pixels": 6,
                "density": 1.0,
                "luma_peak": 250.0,
                "source": "white_core",
            },
        ],
        target["corners"],
    )
    if border_spot is not None or border_reason not in ("border", "outside"):
        raise RuntimeError(
            "target-border false laser was not rejected: {} {}".format(
                border_spot,
                border_reason,
            )
        )
    print("laser border guard: rejected target corner")

    outside_x = max(point[0] for point in target["corners"]) + 20.0
    outside_y = sum(point[1] for point in target["corners"]) / 4.0
    outside_spot, outside_reason = vision["_select_live_laser_spot"](
        [
            {
                "cx": outside_x,
                "cy": outside_y,
                "w": 3,
                "h": 2,
                "pixels": 6,
                "density": 1.0,
                "luma_peak": 250.0,
                "source": "white_core",
            },
        ],
        target["corners"],
        previous_center=(outside_x, outside_y),
        allow_outside_target=True,
    )
    if outside_spot is None:
        raise RuntimeError(
            "outside-target laser recovery was rejected: " + outside_reason
        )
    print("laser recovery: accepted anchored spot outside target")

    jump_tracker = vision["LiveLaserSpotTracker"]()
    jump_tracker.last = {
        "cx": 327.0,
        "cy": 249.0,
        "source": "white_core",
        "pixels": 9,
        "density": 0.75,
        "w": 4,
        "h": 3,
        "luma_peak": 250.0,
    }
    jump_tracker.search_anchor = dict(jump_tracker.last)
    jump_candidate = dict(jump_tracker.last)
    jump_candidate.update({"cx": 337.0, "cy": 249.0})

    def fake_jump_find(
        _bgr,
        _target,
        previous_center=None,
        recovery=False,
    ):
        return dict(jump_candidate), "ok"

    laser_globals = vision["LiveLaserSpotTracker"].update.__globals__
    original_laser_find = laser_globals["_find_live_laser_spot"]
    laser_globals["_find_live_laser_spot"] = fake_jump_find
    try:
        first_jump_point, first_jump_status = jump_tracker.update(
            bgr,
            target,
        )
        second_jump_point, second_jump_status = jump_tracker.update(
            bgr,
            target,
        )
    finally:
        laser_globals["_find_live_laser_spot"] = original_laser_find
    if (
        first_jump_point is None
        or first_jump_point.get("source") != "jump_guard"
        or abs(first_jump_point["cx"] - 327.0) > 0.1
        or "jump_pending" not in first_jump_status
    ):
        raise RuntimeError("laser jump guard did not hold first outlier")
    if (
        second_jump_point is None
        or second_jump_point.get("source") != "white_core"
        or second_jump_point["cx"] <= 330.0
    ):
        raise RuntimeError("confirmed laser jump was not accepted")
    print("laser jump: first frame held, second consistent frame accepted")

    laser_tracker = vision["LiveLaserSpotTracker"]()
    laser_tracker.last = {
        "cx": 327.0,
        "cy": 249.0,
        "source": "white_core",
        "pixels": 4,
        "density": 1.0,
        "w": 2,
        "h": 2,
    }
    laser_tracker.search_anchor = dict(laser_tracker.last)
    shifted_target = dict(target)
    shifted_target["corners"] = tuple(
        (point[0] + 20.0, point[1] - 10.0)
        for point in target["corners"]
    )
    anchor_calls = []

    def fake_laser_find(
        _bgr,
        _target,
        previous_center=None,
        recovery=False,
    ):
        anchor_calls.append((previous_center, recovery))
        return None, "test_miss"

    laser_globals["_find_live_laser_spot"] = fake_laser_find
    try:
        held_point, held_status = laser_tracker.update(
            bgr,
            shifted_target,
        )
        expired_point = held_point
        expired_status = held_status
        for _ in range(11):
            expired_point, expired_status = laser_tracker.update(
                bgr,
                shifted_target,
            )
    finally:
        laser_globals["_find_live_laser_spot"] = original_laser_find
    if (
        held_point is None
        or held_point.get("source") != "anchor_hold"
        or held_point.get("held_frames") != 1
    ):
        raise RuntimeError("laser anchor hold was not used on first miss")
    if not anchor_calls or abs(anchor_calls[0][0][0] - 327.0) > 0.5:
        raise RuntimeError(
            "laser anchor moved with target unexpectedly: {}".format(
                anchor_calls
            )
        )
    if anchor_calls[1][1] is not True:
        raise RuntimeError("laser outside-target recovery was not exercised")
    if expired_point is not None or laser_tracker.search_anchor is not None:
        raise RuntimeError("laser anchor did not expire after 12 misses")
    if not str(expired_status).startswith("lost:hold_expired:"):
        raise RuntimeError("laser anchor expiry status is incorrect")
    print("laser anchor: held for 11 misses, expired on frame 12")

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

    snapshot_globals = vision["save_production_snapshot"].__globals__
    original_snapshot_root = snapshot_globals["PRODUCTION_SNAPSHOT_ROOT"]
    original_snapshot_ensure_dir = snapshot_globals["ensure_dir"]
    with tempfile.TemporaryDirectory() as temporary_root:
        snapshot_globals["PRODUCTION_SNAPSHOT_ROOT"] = temporary_root
        snapshot_globals["ensure_dir"] = (
            lambda path: os.makedirs(path, exist_ok=True)
        )
        try:
            snapshot_path = vision["save_production_snapshot"](bgr)
        finally:
            snapshot_globals["PRODUCTION_SNAPSHOT_ROOT"] = (
                original_snapshot_root
            )
            snapshot_globals["ensure_dir"] = original_snapshot_ensure_dir
        if snapshot_path is None or not os.path.isfile(snapshot_path):
            raise RuntimeError("C2 short-press snapshot was not written")
        saved_image = cv2.imread(snapshot_path)
        if saved_image is None or saved_image.shape != bgr.shape:
            raise RuntimeError("C2 snapshot image content mismatch")
    print("snapshot: short C2 press saved current raw frame")

    laser_overlay = np.zeros((40, 40, 3), dtype=np.uint8)
    vision["draw_laser_prediction"](
        laser_overlay,
        {"x": 20.0, "y": 20.0},
    )
    red_pixels = np.count_nonzero(
        (laser_overlay[:, :, 2] == 255) &
        (laser_overlay[:, :, 1] == 0) &
        (laser_overlay[:, :, 0] == 0)
    )
    if red_pixels < 10 or red_pixels > 40:
        raise RuntimeError(
            "laser marker is not a compact point: {}".format(red_pixels)
        )
    print("laser marker: compact point pixels={}".format(red_pixels))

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
    if stub_state["displayed"] != 0:
        raise RuntimeError("disabled preview still sent frames to display")


if __name__ == "__main__":
    main()
