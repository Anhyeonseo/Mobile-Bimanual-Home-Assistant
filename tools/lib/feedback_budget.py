"""Independent wire-time bounds for the G474RE feedback experiment.

UARTs use 8N1. The two servo UARTs must run concurrently, but within each
half-duplex bus every write, READ and reply is serialized. Times are budget
assumptions, not measurements or hard real-time guarantees on the board.
"""
from __future__ import annotations

from so101_arm_bridge.wire import CRC, HEADER, MAX_PAYLOAD


TICK_US = 5_000
CYCLE_US = 4 * TICK_US
WRITE_WINDOW_US = 600
READ_SLOT_US = 1_000
QUIET_US = 100
TAIL_US = 400
PHASES = ((3, 2, 2, 4), (1, 1, 1, 4))
REQUEST_BYTES = 8
REPLY_BYTES = 6 + 15  # FF FF, ID, length, status, registers 56..70, checksum
STATE_BYTES = 36 + 4 * 18
EXTENDED_BYTES = STATE_BYTES + 12 + 18 * 21


def framed_bytes(payload_bytes: int) -> int:
    """Upper bound, including the COBS code byte(s) and zero delimiter."""
    if type(payload_bytes) is not int or not 0 <= payload_bytes <= MAX_PAYLOAD:
        raise ValueError("unsupported actuator payload length")
    decoded = HEADER.size + payload_bytes + CRC.size
    return decoded + decoded // 254 + 2


def _us(nbytes, baud):
    # Round up separately for each frame. Ten bits include start and stop.
    return (10_000_000 * nbytes + baud - 1) // baud


def _host(baud, stall_us):
    # One setpoint per 50 Hz cycle. Count its standard state ACK *and* the
    # separate extended state query. No unsolicited stream or extra heartbeat.
    frames = {
        "batch": framed_bytes(32 + 4 + 18 * 4),
        "batch_ack": framed_bytes(STATE_BYTES),
        "get_state": framed_bytes(4),
        "extended_state": framed_bytes(EXTENDED_BYTES),
    }
    tx = frames["batch"] + frames["get_state"]
    rx = frames["batch_ack"] + frames["extended_state"]
    serialized = sum(_us(n, baud) for n in frames.values())
    # Full-duplex UART line rates are per direction. Budget wall time more
    # conservatively because the SIL host sends synchronous request/reply pairs.
    slack = CYCLE_US - serialized - stall_us
    return dict(baud=baud, max_frame_bytes=frames, request_bytes_per_cycle=tx,
                reply_bytes_per_cycle=rx, request_pct=100 * _us(tx, baud) / CYCLE_US,
                reply_pct=100 * _us(rx, baud) / CYCLE_US,
                extended_reply_us=_us(frames["extended_state"], baud),
                serialized_us=serialized, assumed_extra_stall_us=stall_us,
                slack_us=slack, fits=slack >= 0)


def _bus(profile, bus):
    axes = [axis for axis in profile.axes if axis.bus == bus]
    counts = [sum(a.mode == mode for a in axes) for mode in (0, 1)]
    reads = PHASES[bus]
    if counts != ([7, 4] if bus == 0 else [7, 0]) or sum(reads) != len(axes):
        raise ValueError("axis layout does not match the 18-motor read schedule")
    # Separate broadcast SYNC WRITEs for goal position (42) and speed (46).
    writes = [8 + 3 * count for count in counts if count]
    write_us = sum(_us(n, profile.servo_baud) for n in writes)
    wire_bytes = len(reads) * sum(writes) + sum(reads) * (REQUEST_BYTES + REPLY_BYTES)
    peak_slack = TICK_US - WRITE_WINDOW_US - max(reads) * READ_SLOT_US - TAIL_US
    return dict(bus=bus, reads_per_tick=list(reads), writes_per_tick=writes,
                write_bytes_per_tick=sum(writes), write_us=write_us,
                write_slack_us=WRITE_WINDOW_US - write_us,
                wire_bytes_per_cycle=wire_bytes,
                utilization_wire_pct=100 * _us(wire_bytes, profile.servo_baud) / CYCLE_US,
                peak_slot_slack_us=peak_slack,
                fits=write_us <= WRITE_WINDOW_US and peak_slack >= 0)


def calculate(profile, *, turn_us=10, answer_delay_us=600, host_stall_us=0):
    """Return JSON data for a steady 20 ms cycle, or a latency stress case.

    turn_us and answer_delay_us are non-overlapping parts of the gap from
    the last request bit to the first response bit. The default split is a
    hypothetical deadline-edge case. Replace it with measured bounds when
    available. host_stall_us is the *total* extra cost of both transactions.
    """
    if any(type(t) is not int or t < 0 for t in (turn_us, answer_delay_us, host_stall_us)):
        raise ValueError("delays must be nonnegative integer microseconds")
    if any(type(b) is not int or b < 1 for b in (profile.host_baud, profile.servo_baud)):
        raise ValueError("baud must be a positive integer")
    if len(profile.axes) != 18:
        raise ValueError("expected 18 motors")
    buses = [_bus(profile, i) for i in range(2)]
    wire = _us(REQUEST_BYTES, profile.servo_baud) + _us(REPLY_BYTES, profile.servo_baud)
    deadline = READ_SLOT_US - QUIET_US
    limit = deadline - wire
    slack = limit - turn_us - answer_delay_us
    read = dict(baud=profile.servo_baud, request_bytes=REQUEST_BYTES, reply_bytes=REPLY_BYTES,
                wire_us=wire, slot_us=READ_SLOT_US, quiet_us=QUIET_US, deadline_us=deadline,
                max_extra_delay_us=limit, assumed_turn_us=turn_us,
                assumed_answer_delay_us=answer_delay_us, response_end_us=deadline - slack,
                slack_us=slack, fits=slack >= 0,
                # Latest minus earliest possible last-byte times. This does
                # not bound when the internal motor registers were sampled.
                last_four_completion_skew_bound_us=3 * READ_SLOT_US + limit,
                sweep_completion_skew_bound_us=3 * TICK_US + 3 * READ_SLOT_US + limit)
    host = _host(profile.host_baud, host_stall_us)
    # Core/Inc/servo_feedback_completion.h reserves 4450 us before a control
    # tick, with 4000 us to respond and 4200 us to retire one transaction.
    legacy = dict(response_window_us=4000, retire_limit_us=4200, launch_reserve_us=4450,
                  one_stall_over_slot_us=4200 - READ_SLOT_US,
                  launch_slack_us=TICK_US - WRITE_WINDOW_US - 4450,
                  host_115200=_host(115200, 0))
    return dict(measured=False, cycle_us=CYCLE_US, tick_us=TICK_US,
                simultaneous_servo_uarts=True, write_window_us=WRITE_WINDOW_US,
                tail_guard_us=TAIL_US, read=read, buses=buses, host=host, legacy=legacy,
                fits=all(b["fits"] for b in buses) and read["fits"] and host["fits"],
                exclusions=["unmeasured ST-LINK VCP/USB scheduling and buffering",
                            "firmware processing, OS scheduling and actual UART jitter",
                            "startup scans, extra queries, retries and fault recovery"])
