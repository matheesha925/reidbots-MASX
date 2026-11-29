"""Configuration and hardware parameters for REIDBOTS eLLo robot."""

# Robot Physical Dimensions (from ROBOT_SPEC.md)
WHEEL_RADIUS = 0.10        # meters
AXLE_TRACK = 0.34          # distance between wheel centers (meters)
CHASSIS_LENGTH = 0.35      # meters
CHASSIS_WIDTH = 0.26       # meters
IR_ARRAY_X_OFFSET = 0.13   # distance from wheel axle to IR sensor array (meters)

# Sensor Geometry
IR_SPACING = 0.025         # meters between IR sensors
IR_POSITIONS = [0.075, 0.050, 0.025, 0.0, -0.025, -0.050, -0.075]  # Left (+) to Right (-)

# IR Sensor Thresholds (calibrated from Webots Venus terrain)
IR_GROUND_NOMINAL = 200.0  # Nominal ground reflectance outside start zone
IR_LINE_NOMINAL = 100.0    # Black guide line reflectance
IR_LINE_THRESHOLD = 150.0  # Threshold below which sensor sees line
IR_DARKNESS_BASE = 180.0   # Base for darkness calculation

# Front Obstacle Sensor (IR DistanceSensor, 0m -> 1000, 0.5m -> 0)
OBSTACLE_DISTANCE_THRESHOLD = 160.0  # Triggers at ~0.42 m clearance, safe stop

# Line Following PID
KP_LINE = 44.0
KD_LINE = 11.0
CRUISE_SPEED = 4.2         # rad/s (~0.42 m/s linear)
ALIGN_SPEED = 2.4          # rad/s while aligning to junction center
TURN_SPEED = 2.2           # rad/s while pivoting in place

# Checkpoint Colors & LED Hex Codes
LED_COLORS = {
    "GREEN": 0x00FF00,
    "RED": 0xFF0000,
    "BLUE": 0x0000FF,
    "YELLOW": 0xFFFF00,
}

CHECKPOINT_SEQUENCE = ["GREEN", "RED", "BLUE", "YELLOW"]
