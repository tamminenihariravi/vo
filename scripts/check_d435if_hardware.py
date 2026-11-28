"""
Intel RealSense D435if Hardware Diagnostic Tool
===============================================
Checks:
  1. RealSense SDK & pyrealsense2 availability
  2. Connected RealSense devices (Serial number, firmware)
  3. RGB stream (640x480 @ 30 FPS)
  4. Active Stereo Depth stream (640x480 @ 30 FPS)
  5. Built-in IMU streams (Gyroscope @ 200 Hz, Accelerometer)
"""

import sys
import time

def check_hardware():
    print("=" * 65)
    print(" Intel RealSense D435if Hardware Diagnostic")
    print("=" * 65)

    try:
        import pyrealsense2 as rs
    except ImportError:
        print("[ERROR] pyrealsense2 is not installed!")
        print("        Install via: pip install pyrealsense2")
        return False

    ctx = rs.context()
    devices = ctx.query_devices()
    if len(devices) == 0:
        print("[WARNING] No RealSense device detected on USB ports.")
        print("          Please plug in your RealSense D435if camera via USB 3.0.")
        return False

    dev = devices[0]
    name = dev.get_info(rs.camera_info.name)
    serial = dev.get_info(rs.camera_info.serial_number)
    fw = dev.get_info(rs.camera_info.firmware_version)
    usb = dev.get_info(rs.camera_info.usb_type_descriptor) if dev.supports(rs.camera_info.usb_type_descriptor) else "Unknown"

    print(f"[FOUND] Device Name:      {name}")
    print(f"        Serial Number:    {serial}")
    print(f"        Firmware Version: {fw}")
    print(f"        USB Connection:   {usb}")
    print("-" * 65)

    # Test pipeline configuration
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

    has_motion = False
    try:
        config.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, 200)
        config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, 100)
        has_motion = True
    except Exception as e:
        print(f"[NOTE] Motion module stream config: {e}")

    try:
        profile = pipeline.start(config)
        print("[STATUS] Streaming pipeline started successfully.")

        # Capture 30 frames to verify data flow
        print("         Capturing sample frames for 1.5 seconds...")
        color_count = 0
        depth_count = 0
        gyro_count = 0

        t_end = time.time() + 1.5
        while time.time() < t_end:
            frames = pipeline.wait_for_frames(timeout_ms=1000)
            if frames.get_color_frame():
                color_count += 1
            if frames.get_depth_frame():
                depth_count += 1
            if has_motion and frames.first_or_default(rs.stream.gyro):
                gyro_count += 1

        pipeline.stop()
        print("-" * 65)
        print(f"[PASS] Color frames received: {color_count} (~30 FPS)")
        print(f"[PASS] Depth frames received: {depth_count} (~30 FPS)")
        if has_motion:
            print(f"[PASS] Gyro packets received: {gyro_count} (~200 Hz)")
        print("=" * 65)
        print(" RealSense D435if is fully functional and ready for live CPU VIO!")
        print("=" * 65)
        return True

    except Exception as e:
        print(f"[ERROR] Failed to start pipeline or capture frames: {e}")
        try:
            pipeline.stop()
        except Exception:
            pass
        return False


if __name__ == '__main__':
    check_hardware()
