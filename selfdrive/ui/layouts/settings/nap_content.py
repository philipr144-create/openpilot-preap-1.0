"""Shared NAP settings content.

Constants and user-facing text used by the NAP settings panels. Both UI trees
import from here so the safety-critical instruction strings (EPAS flash,
calibration, restore) have a single source.
"""

# Preset values for float/int params exposed as multiple-button selectors.
BRAKE_FACTOR_PRESETS = [0.5, 1.0, 1.5, 2.0]
PEDAL_CAN_BUS_VALUES = [0, 2]

# Follow distance is a 1..7 enum; values match the tap-spoof step on the stalk.
FOLLOW_DISTANCE_MIN = 1
FOLLOW_DISTANCE_MAX = 7

# Radar lateral offset bounds (meters). Added to radar yRel in
# radar_interface.py. Negative = shift toward left; positive = toward right.
# ~0.27 is typical for the 3D-printed factory-location mount.
RADAR_OFFSET_MIN = -2.0
RADAR_OFFSET_MAX = 2.0


CALIBRATE_PEDAL_INSTRUCTIONS = """\
NAP Pedal Calibrator

This script calibrates the comma pedal interceptor for your pre-AP Tesla Model S.

PRECONDITIONS:
  1. Car must be ON
  2. Gear must be in NEUTRAL
  3. Brake pedal must be PRESSED and held
  4. Do NOT press the accelerator pedal during calibration

The calibration process will:
  - Detect pedal zero position
  - Detect pedal maximum position
  - Fine-tune the scale factor
  - Validate the calibration values
  - Save calibration to params

Press START when ready to begin calibration."""


CALIBRATE_RADAR_INSTRUCTIONS = """\
NAP Radar Calibrator

This script displays filtered radar points to help align the Bosch radar.

PRECONDITIONS:
  1. Vehicle must be safely parked
  2. Radar must be properly mounted and connected
  3. Place a calibration target 3-10m ahead, centered on the vehicle axis

The calibration display will show:
  - Radar points within 2.5-14.5m ahead
  - Lateral offset from center
  - Adjust radar aim until target shows ~0.0m lateral

Press START when ready to begin."""


TEST_RADAR_INSTRUCTIONS = """\
NAP Radar Test

This script displays live radar data for testing and verification.

The test will show:
  - All detected radar points
  - Distance and relative velocity
  - Track status and confidence

This is useful for:
  - Verifying radar installation
  - Checking radar alignment
  - Debugging radar issues

Press START to begin the radar test."""


FLASH_EPAS_INSTRUCTIONS = """\
EPAS Firmware Flash

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will modify your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the flash if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the flash will brick the EPAS module

RISKS:
  - Incorrect firmware can disable power steering
  - Interrupted flash can brick the EPAS module
  - This modification may void warranties

Only proceed if you:
  - Fully understand the implications
  - Have backup EPAS firmware available
  - Are comfortable with the risks involved

Press START only if you accept these risks."""


BACKUP_EPAS_INSTRUCTIONS = """\
EPAS Firmware Backup

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on. If the car
   is not on, the script will time out.)

This action only reads the stock EPAS firmware and saves it.
No flashing or firmware modifications are performed.

Run this before any Flash operation so you have a local backup.

PRECONDITIONS:
  - Stable 12V power
  - Do not power-cycle during extraction

Press START to extract the EPAS firmware backup."""


RESTORE_EPAS_INSTRUCTIONS = """\
EPAS Firmware Restore

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will reflash your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the restore if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the restore will brick the EPAS module

This operation:
  - Uses the extracted stock EPAS firmware image
  - May take several minutes to complete
  - Should NOT be interrupted once started

RISKS:
  - Interrupted flash can brick the EPAS module
  - Incorrect image can disable power steering

Only proceed if you:
  - Need to return to stock EPAS firmware
  - Understand and accept the risks

Press START only if you accept these risks."""


ACKNOWLEDGMENTS_INTRO = "Special thanks to the following members. This project wouldn't be possible without you:"

ACKNOWLEDGMENTS_NAMES = [
  "Boggyver and the Tinkla Project",
  "Lukas Loetkolben",
  "Johnmr1",
  "SeriouslySerious",
  "Pod042",
  "1FrostlySlime",
]


def acknowledgments_html() -> str:
  """Render the acknowledgments block as HTML for HtmlRenderer."""
  names_html = "<br>".join(f"<b>{n}</b>" for n in ACKNOWLEDGMENTS_NAMES)
  return f"<p>{ACKNOWLEDGMENTS_INTRO}</p><p>{names_html}</p>"


def acknowledgments_text() -> str:
  """Render the acknowledgments block as plain text."""
  bullets = "\n".join(f"  {n}" for n in ACKNOWLEDGMENTS_NAMES)
  return f"{ACKNOWLEDGMENTS_INTRO}\n\n{bullets}"


def find_preset_index(presets: list, value, default: int = 0) -> int:
  """Find the closest matching preset index for a given value."""
  try:
    return presets.index(value)
  except ValueError:
    return min(range(len(presets)), key=lambda i: abs(presets[i] - value))


# --- Pre-AP Custom Toggles ---

PREAP_TOGGLES = [
    {
        "param": "NAPLowSpeedHandoff",
        "title": "Low-Speed Brake Handoff",
        "description": "Below 7 mph, braking pauses speed control. You must hold the car stopped. Release both pedals, then press the accelerator to request resume. Requires Brake + Throttle Resume. Brake release alone never starts the car.",
        "type": "bool"
    },
    {
        "param": "NAPAutoExpSpeedSwitch",
        "title": "Auto Exp/Normal Speed Switch",
        "description": "Automatically switch to Experimental mode below 35 mph for city driving and back to Normal mode above 42 mph on highways.",
        "type": "bool"
    },
    {
        "param": "NAPBrakeThrottleResume",
        "title": "Brake + Throttle Resume",
        "description": "After braking out of pedal speed control, release the brake and briefly tap then release the accelerator below 7 mph to resume. Brake release alone never resumes.",
        "type": "bool"
    },
    {
        "param": "NAPCityTurns",
        "title": "City Turns",
        "description": "Use the turn signal to help guide city turns below 20 mph.",
        "type": "bool"
    },
    {
        "param": "NAPWideLowSpeedTurns",
        "title": "Wider Low-Speed Turns",
        "description": "Take a wider entrance on tight signaled turns to reduce curb cutting.",
        "type": "bool"
    },
    {
        "param": "NAPLowSpeedSteeringRate",
        "title": "Low-Speed Steering Assist",
        "description": "Allow faster steering movement during tight signaled turns below 25 mph.",
        "type": "bool"
    },
    {
        "param": "NAPTapLaneChange",
        "title": "Tap Lane Change",
        "description": "Request one lane change with a brief turn-signal tap.",
        "type": "bool"
    },
    {
        "param": "NAPNavigationManeuvers",
        "title": "Navigation Maneuvers",
        "description": "Allow fresh navigation instructions to guide upcoming maneuvers.",
        "type": "bool"
    },
    {
        "param": "NAPMapDrivingAssist",
        "title": "Map Driving Assist",
        "description": "Use fresh map context to reduce cruise speed for mapped road features even when route navigation is not active. Map data may only lower the speed target; vision, radar, and the driver remain authoritative.",
        "type": "bool"
    },
    {
        "param": "NAPCornerAssist",
        "title": "Corner Assist",
        "description": "Adjust supported controls when approaching detected corners.",
        "type": "bool"
    },
    {
        "param": "NAPTurnPropulsionAssist",
        "title": "Turn Propulsion Assist",
        "description": "Autonomous throttle modulation and launch assist through turns and from a stop using steering and map context.",
        "type": "bool"
    },
    {
        "param": "NAPHighwayExitAssist",
        "title": "Highway Exit Assist",
        "description": "Automatically prepares and slows for interstate off-ramps and highway forks using GPS and navigation intent.",
        "type": "bool"
    },
    {
        "param": "NAPPredictiveGrade",
        "title": "Predictive Grade Assist",
        "description": "Model pitch and road grade compensation for smooth uphill and downhill speed holding.",
        "type": "bool"
    },
    {
        "param": "NAPAnticipatorySpeedLimits",
        "title": "Anticipatory Speed Limits",
        "description": "Smoothly decelerates in advance of upcoming lower speed limit zones using forward offline map geometry.",
        "type": "bool"
    }
]

PREAP_DEV_TOGGLES = [
    {
        "param": "NAPParkedSignalTest",
        "title": "Parked Signal Testing",
        "description": "Allow diagnostic vehicle-signal tests only while safely parked.",
        "type": "bool"
    }
]
