"""Host-side settings for talking to the Vyper (Marlin) over USB serial."""

BAUDRATE = 115200  # matches BAUDRATE in Marlin/Configuration.h
BOOT_DELAY_S = 3.0  # wait after opening the port (board resets) before sending
ACK_TIMEOUT_S = 10.0  # no "ok" (or "busy:") for this long -> retransmit the same line
FEEDRATE = 1200  # mm/min for jog and go-to moves
POSITION_INTERVAL_MS = 500  # how often M114 (current position) is polled
JOG_STEPS_MM = ("0.1", "1", "10", "50")
DEFAULT_JOG_STEP_MM = "10"

# Rotary base (Marlin's E axis, in degrees of the plate). The firmware default cap is
# 30 deg/s, so every rotation first raises it with M203 E<speed>.
ROTATE_SPEEDS_DEG_S = ("10", "30", "60", "90", "120")
DEFAULT_ROTATE_SPEED_DEG_S = "60"
ROTATE_FEEDRATE = int(DEFAULT_ROTATE_SPEED_DEG_S) * 60  # deg/min, default for scripts
ROTATE_STEPS_DEG = ("1", "5", "15", "45", "90", "180")
DEFAULT_ROTATE_STEP_DEG = "15"
