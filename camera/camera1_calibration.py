import math
import numpy as np

# Robot Arm Origin (Reference Frame)
ROBOT_POS = (0.0, 0.0, 0.0)

# Camera 1 Position relative to Robot Arm
CAM1_POS = (50.0, 30.0, 13.0)
GEAR_RATIO = 3.0  # 3 degrees of servo = 1 degree of camera rotation

# Calibration test points: (x, y, z, servo_angle)
CALIBRATION_DATA = [
    (60, -10, 0, 37),
    (50, -10, 0, 91),
    (40, -10, 0, 146),

    (30, -20, 0, 175),
    (40, -20, 0, 120),
    (50, -20, 0, 73),
    (60, -20, 0, 26),

    (60, -30, 0, 55),
    (50, -30, 0, 83),
    (40, -30, 0, 130),
    (30, -30, 0, 164),


]


def calibrate_offset(data, cam_pos=CAM1_POS, gear_ratio=GEAR_RATIO):
    """Finds the camera's zero-offset angle (in degrees) relative to the -Y axis."""
    cam_x, cam_y, _ = cam_pos
    offsets = []

    for x, y, z, servo_angle in data:
        dx = x - cam_x
        dy = y - cam_y
        true_angle_deg = math.degrees(math.atan2(dx, -dy))
        offset = true_angle_deg + (servo_angle / gear_ratio)
        offsets.append(offset)

    # Median ignores single backlash spikes like the 126° reading
    return float(np.median(offsets))


def get_x_position(servo_angle, known_y, offset_deg, cam_pos=CAM1_POS, gear_ratio=GEAR_RATIO):
    """Calculates the bottle's X coordinate given the servo angle and a known Y position."""
    cam_x, cam_y, _ = cam_pos
    camera_angle_deg = offset_deg - (servo_angle / gear_ratio)
    theta_rad = math.radians(camera_angle_deg)

    return cam_x + (cam_y - known_y) * math.tan(theta_rad)


if __name__ == "__main__":
    calibrated_offset = calibrate_offset(CALIBRATION_DATA)
    print(f"Calibrated Zero-Offset: {calibrated_offset:.2f}°\n")

    print("--- Verification (Predicting X from Known Y) ---")
    for actual_x, y, z, servo in CALIBRATION_DATA:
        pred_x = get_x_position(servo, y, calibrated_offset)
        error = pred_x - actual_x
        print(f"Y={y:3d}, Servo={servo:3d}° -> Predicted X: {pred_x:6.2f} (Actual: {actual_x:2d}, Error: {error:+5.2f})")