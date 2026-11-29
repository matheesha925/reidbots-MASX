"""Sensor acquisition and processing modules for eLLo robot."""

from controller import Camera
import config

def get_camera_center_rgb(camera):
    """Sample center region of a 32x32 downward camera and return average (R, G, B)."""
    image = camera.getImage()
    if image is None:
        return (0.0, 0.0, 0.0)
    width = camera.getWidth()
    height = camera.getHeight()
    total_r, total_g, total_b = 0.0, 0.0, 0.0
    count = 0
    # Sample a 4x4 patch in the center
    for y in range(height // 2 - 2, height // 2 + 2):
        for x in range(width // 2 - 2, width // 2 + 2):
            total_r += Camera.imageGetRed(image, width, x, y)
            total_g += Camera.imageGetGreen(image, width, x, y)
            total_b += Camera.imageGetBlue(image, width, x, y)
            count += 1
    return (total_r / count, total_g / count, total_b / count)

def classify_floor_color(r, g, b):
    """
    Classify sampled RGB into one of: 'GREEN', 'RED', 'BLUE', 'YELLOW', or 'GROUND'.
    
    Calibration notes:
      - START_ZONE: (30, 85, 30) -> Dark green (not a checkpoint)
      - STATION_GREEN: (75, 132, 70) -> Bright green (G > 100, R > 50)
      - STATION_RED: (240, 30, 25) -> High R, low G/B
      - STATION_BLUE: (105, 130, 248) -> High B, B > R+30
      - STATION_YELLOW: (255, 205, 25) -> High R, High G, low B
      - VENUS_GROUND: (75, 37, 30) -> Reddish brown
    """
    # 1. Yellow Checkpoint: high R (>120), high G (>100), low B (<70)
    if r > 120 and g > 100 and b < 70:
        return "YELLOW"
    
    # 2. Red Checkpoint: dominant R (>130), low G and B
    if r > 130 and r > g + 40 and r > b + 40:
        return "RED"
    
    # 3. Blue Checkpoint: dominant B (>120), B distinctly higher than R and G
    if b > 120 and b > r + 30 and b > g + 20:
        return "BLUE"
    
    # 4. Green Checkpoint: dominant G (>100), G > R+25 and G > B+25, and R > 45 (to reject dark START zone)
    if g > 100 and g > r + 25 and g > b + 25 and r > 45:
        return "GREEN"
    
    return "GROUND"

def process_ir_array(ir_sensors):
    """
    Process readings from 7 downward IR sensors.
    Returns:
      - ir_vals: raw values [s0..s6]
      - line_error: weighted centroid error (-0.075 to +0.075 m), or None if line lost
      - total_darkness: sum of darkness signals
      - left_branch: True if left sensors detect a perpendicular branch
      - right_branch: True if right sensors detect a perpendicular branch
      - straight_present: True if central sensors see a line ahead
    """
    ir_vals = [s.getValue() for s in ir_sensors]
    darkness = [max(0.0, config.IR_DARKNESS_BASE - v) for v in ir_vals]
    total_darkness = sum(darkness)
    
    # Centroid line error
    if total_darkness > 15.0:
        line_error = sum(w * d for w, d in zip(config.IR_POSITIONS, darkness)) / total_darkness
    else:
        line_error = None
        
    # Branch detection: require BOTH outer sensors (5cm and 7.5cm out) so a slight
    # wobble on the central 4cm line never false-triggers a perpendicular branch
    left_branch = (ir_vals[0] < config.IR_LINE_THRESHOLD and ir_vals[1] < config.IR_LINE_THRESHOLD)
    right_branch = (ir_vals[5] < config.IR_LINE_THRESHOLD and ir_vals[6] < config.IR_LINE_THRESHOLD)
    straight_present = (ir_vals[2] < config.IR_LINE_THRESHOLD or 
                        ir_vals[3] < config.IR_LINE_THRESHOLD or 
                        ir_vals[4] < config.IR_LINE_THRESHOLD)
    
    return ir_vals, line_error, total_darkness, left_branch, right_branch, straight_present

def is_obstacle_detected(front_sensor):
    """Returns True if the front distance sensor detects a rock within safe stopping distance."""
    return front_sensor.getValue() > config.OBSTACLE_DISTANCE_THRESHOLD
