"""Translate validated policy rows into conditioned 20 ms motion samples.

This stage has no session clock or command queue. The executor decides which
of the samples can be applied within a policy result's lifetime.
"""
from __future__ import annotations

import math

# Shared admission bounds for policy messages and the executor.
PERIOD = 20
MAX_AGE = 500
MAX_ROWS = 128
_LIFT_WINDOW_M = .020
_LIFT_STEP_M_PER_MS = .00008
_LIFT_JUMP_M = .0064
_RACK_WINDOW_M = .004
_RACK_AXES = (6, 13)
_RACK_SPEED = .025   # m/s of total opening
_RACK_ACCEL = .060   # m/s²
_RACK_BRAKE = .072   # m/s², inside the simulated free-running braking limit
_RACK_APPROACH = 12.5  # 1/s near the endpoint
_RACK_CRAWL = .0006   # m/s, so the last fraction of a count finishes
_RACK_MAX_M = .050
_EDGE_APPROACH = 5.    # 1/s near either travel limit
_EDGE_CRAWL = .00025  # m/s


def _rack_delta(position, distance, last_step, *, incremental=False):
    """Shape each 20 ms command from its remaining travel and prior increment.

    A reversal starts a new ramp. An immediate hold is always allowed.
    Distances are in rack coordinates, independent of fingertip contact.
    """
    dt = PERIOD / 1000
    remaining = abs(distance)
    forward = abs(last_step) / dt if distance * last_step > 0 else 0.
    # A servo count past either end can invalidate the next register sample.
    # Approach the physical limit more slowly without changing the endpoint.
    clearance = _RACK_MAX_M - position if distance > 0 else position
    # A velocity sample is travel during one tick, not a stop at its
    # endpoint. Applying the position approach law there cuts a 50 Hz
    # stream to 25% of its rate. Still brake towards the physical edge.
    braking = clearance if incremental else remaining
    speed = min(_RACK_SPEED, forward + _RACK_ACCEL * dt,
                math.sqrt(2 * _RACK_BRAKE * braking),
                max(_EDGE_CRAWL, _EDGE_APPROACH * clearance))
    if not incremental:
        speed = min(speed, max(_RACK_CRAWL, _RACK_APPROACH * remaining))
    return math.copysign(min(remaining, speed * dt), distance)


def _rack_bounds(anchor, widths):
    return tuple((i, max(0., min(anchor[i], width - _RACK_WINDOW_M)),
                  min(_RACK_MAX_M, max(anchor[i], width + _RACK_WINDOW_M)))
                 for i, width in zip(_RACK_AXES, widths, strict=True))


def _stage_racks(checked, anchor, widths):
    """Bound planned rack travel from feedback, inside the MCU's 6 mm trip.

    The motor reports rack position, not TPU fingertip separation. A new
    observation is required to advance the window on longer strokes. Never
    move an existing hold because a noisy sample shifted the window.
    """
    bounds = _rack_bounds(anchor, widths)
    staged = []
    for row, flags in checked:
        target = list(row)
        for i, low, high in bounds:
            target[i] = min(high, max(low, row[i]))
        if tuple(target) != row:
            flags = (*flags, "jaw_follow")
        staged.append((tuple(target), flags))
    return staged


def _stage_lift(checked, initial_height, measured_height, dt, lift_only):
    """Keep the plan within 20 mm of feedback, inside the MCU's 30 mm guard."""
    staged = []
    height = initial_height
    for row, flags in checked:
        target = row[17]
        if lift_only:
            # A dedicated height goal may need multiple producer renewals.
            step = dt * _LIFT_STEP_M_PER_MS
            target = min(height + step, max(height - step, target))
        target = min(measured_height + _LIFT_WINDOW_M,
                     max(measured_height - _LIFT_WINDOW_M, target))
        if target != row[17]:
            if not lift_only and abs(row[17] - height) > _LIFT_JUMP_M:
                raise ValueError("lift trajectory exceeds feedback window")
            flags = (*flags, "lift_follow")
        staged.append(((*row[:17], target), flags))
        height = target
    return staged


def _sample_interval(checked, anchor, previous, start, end, dt, limits, *,
                     rack_steps=None, incremental_bounds=None):
    """Average twist over this tick and interpolate positions at its end."""
    first = start // dt
    last = (end - 1) // dt
    twist = [0., 0., 0.]
    flags = []
    for index in range(first, last + 1):
        row, corrections = checked[index]
        flags.extend(corrections)
        boundary = (index + 1) * dt
        overlap = min(end, boundary) - max(start, index * dt)
        # Even a partial final tick occupies a full MCU period. Weighting
        # by PERIOD preserves the displacement requested by the producer.
        for axis in range(3):
            twist[axis] += row[14 + axis] * (overlap / PERIOD)
        if start < boundary < end:
            # Reject an unsafe intermediate impulse even if it averages away.
            limits.condition(previous, row, PERIOD)

    fraction = (end - last * dt) / dt
    right = checked[last][0]
    if fraction == 1:
        request = list(right)
    else:
        left = checked[last - 1][0] if last else anchor
        request = [a + (b - a) * fraction for a, b in zip(left, right, strict=True)]
    request[14:17] = twist
    if incremental_bounds is not None:
        # Recover this tick's requested travel from the decoded source
        # positions. Unexecuted travel must not leak into a later hold or
        # reversal, even inside one chunk or across a partial input row.
        left = checked[first - 1][0] if first else anchor
        alpha = (start - first * dt) / dt
        for i, low, high in incremental_bounds:
            prior = left[i] + alpha * (checked[first][0][i] - left[i])
            desired = previous[i] + (request[i] - prior)
            request[i] = min(high, max(low, desired))
            if request[i] != desired:
                flags.append("jaw_follow")
    if rack_steps is not None:
        for i, last_step in zip(_RACK_AXES, rack_steps, strict=True):
            delta = request[i] - previous[i]
            step = _rack_delta(previous[i], delta, last_step, incremental=incremental_bounds is not None)
            if step != delta:
                request[i] = previous[i] + step
                flags.append("jaw_slew")
    point, corrections = limits.condition(previous, request, PERIOD)
    return point, tuple(dict.fromkeys([*flags, *corrections]))


def _resample(anchor, rows, dt, limits, *, lift_position=None, lift_only=False,
              rack_widths=None, rack_steps=(0., 0.), incremental_racks=False):
    """Validate all source endpoints before yielding any conditioned points.

    Positions interpolate between source rows. Slew limits always use the
    previous conditioned point, which may differ from the source trajectory.
    """
    checked = tuple(limits.endpoint(row) for row in rows)
    incremental_bounds = None
    if rack_widths is not None and incremental_racks:
        incremental_bounds = _rack_bounds(anchor, rack_widths)
    elif rack_widths is not None:
        checked = _stage_racks(checked, anchor, rack_widths)
    if lift_position is not None:
        checked = _stage_lift(checked, anchor[17], lift_position, dt, lift_only)

    total = dt * len(checked)
    previous = anchor
    for start in range(0, total, PERIOD):
        end = min(start + PERIOD, total)
        point, corrections = _sample_interval(
            checked, anchor, previous, start, end, dt, limits,
            rack_steps=rack_steps if rack_widths is not None else None,
            incremental_bounds=incremental_bounds)
        if rack_widths is not None:
            rack_steps = tuple(point[i] - previous[i] for i in _RACK_AXES)
        previous = point
        yield previous, corrections
