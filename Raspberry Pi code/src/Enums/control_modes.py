# control_modes.py

from enum import Enum, auto

class ControlMode(Enum):
    ZEROING = auto()
    # Second half of zeroing: constant-velocity, force-capped descent until sensing sees the chest-contact current spike
    ZEROING_DESCENT = auto()
    COMPRESSIONS = auto()
    # Deprecated: streams every setpoint along the stroke instead of COMPRESSIONS' capped moves to the stroke extremes.
    # Kept for profiles the caps can't produce
    COMPRESSIONS_STREAMED_DEPRECATED = auto()
    HOLD_POSITION = auto()
    PAUSE_RETRACT = auto()
    ABORT_RETRACT = auto()
    