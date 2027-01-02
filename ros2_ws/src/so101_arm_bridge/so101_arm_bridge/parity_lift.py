"""Unit conversion for the pre-referenced simulation of legacy lift ID 10.

The demo firmware profile specifies 87,287 μm per 4096-count turn and a
negative encoder and motor direction for upward travel. The earlier recorded
29,762 counts in about 298 s support modelling a speed word of 100 as 100
counts/s. The loaded speed curve and holding torque are not identified.
"""
from __future__ import annotations

UM_PER_TURN = 87_287
COUNTS = 4096
M_PER_COUNT = UM_PER_TURN / (1_000_000 * COUNTS)
START_UM = 200_000
# A fixture datum close to the register boundary exercises wrap on a 12 mm rise.
START_RAW = 128


def position_word(height_um):
    """Raw absolute motor position, modulo one turn, upward counts negative."""
    return (START_RAW - round((height_um - START_UM) * COUNTS / UM_PER_TURN)) % COUNTS


def linear_velocity(raw):
    """Convert a signed motor speed goal to positive-up metres per second."""
    return -raw * M_PER_COUNT


def speed_word(velocity_m_s):
    """Convert measured positive-up velocity to a signed motor speed word."""
    return -round(velocity_m_s / M_PER_COUNT)
