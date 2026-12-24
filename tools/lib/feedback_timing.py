"""Exercise the actual v3 codec and controller on a delayed full-duplex link.

Both endpoints share the simulated MCU clock. HELLO is setup only. For every
subsequent transfer, count actual 8N1 bytes, add a deterministic stall and
round delivery up to a 5 ms controller boundary. This tests scheduling and
causality, not real buffer capacity, oscillator drift or interrupt latency.
"""
from __future__ import annotations

import struct

from so101_arm_bridge.motor_feedback import REQUEST, ReplyStream, parse_snapshot
from so101_arm_bridge.whole_body_sil import (
    ARM, BATCH, GET_STATE, SAMPLE, START, TICK_MS, Status, WholeBodyLab, encode,
)
from so101_arm_bridge.wire import ProtocolError
from .feedback_bus import RegisterBus
from .whole_body_validation import require


def _delay_ms(size, baud, stall_us):
    tick_us = TICK_MS * 1000
    wire_us = (10_000_000 * size + baud - 1) // baud
    return TICK_MS * ((wire_us + stall_us + tick_us - 1) // tick_us)


class _Link:
    """One in-flight frame per direction. A request may overlap a prior reply."""

    def __init__(self, lab):
        self.lab = lab
        self.pending = None
        self.received = []
        self.moving = []
        self.reader = ReplyStream()

    def until(self, at):
        lab = self.lab
        require(at >= lab.now and (at - lab.now) % TICK_MS == 0, "missed host slot")
        while lab.now < at:
            lab.advance(TICK_MS)
            if any(lab.plant.last_speeds[:3]):
                self.moving.append(lab.now)
            if self.pending and self.pending[0] == lab.now:
                _, kind, seq, sent, processed, packet = self.pending
                self.pending = None
                # Exercise split serial reads through the Jetson framing code.
                frames = [f for k in range(0,len(packet),64)
                          for f in self.reader.feed(packet[k:k+64])]
                require(frames==[packet] and not self.reader.overflow,"host framing lost data")
                packet = frames[0]
                snap = None
                if kind == GET_STATE:
                    snap = parse_snapshot(packet, seq, lab.profile, boot=lab.boot,
                                          session=lab.session, epoch=lab.epoch, now=lab.now)
                    status = snap.status
                else:
                    status = Status.parse(packet, seq)
                    require((status.boot, status.session, status.epoch, status.crc)
                            == (lab.boot, lab.session, lab.epoch, lab.profile.crc32),
                            "wrong peer in timed acknowledgement")
                require(status.now == processed, "wrong MCU response timestamp")
                self.received.append((kind, sent, lab.now, status, snap))

    def send(self, kind, payload, tx_stall_us=0, rx_stall_us=0):
        lab = self.lab
        sent = lab.now
        lab.sequence += 1
        data = encode(kind, lab.sequence, sent, payload)
        baud = lab.profile.host_baud
        self.until(sent + _delay_ms(len(data), baud, tx_stall_us))
        require(self.pending is None, "overlapping MCU transmissions")
        reply = lab.exchange(data)
        require(reply, "missing timed response")
        due = lab.now + _delay_ms(len(reply), baud, rx_stall_us)
        self.pending = (due, kind, lab.sequence, sent, lab.now, reply)


def _point(lab, lookahead_ms, number):
    target = list(START)
    target[3] = .004 * (number + 1)  # elbow roll and base move together
    target[14] = .02
    # A long command lifetime isolates the independent 100 ms silence cutoff.
    prefix = lab.identity() + struct.pack("<4I", lab.now + 160, 1, 0, 0)
    return prefix + SAMPLE.pack(lab.now + lookahead_ms, *lab.plant.to_wire(target))


def _trial(profile, library, geometry, events, lead):
    lab = WholeBodyLab(profile, library, geometry, motor_bus=RegisterBus(), events=events)
    link = _Link(lab)
    require(lab.now == 20, "missing initial register sweep")
    link.send(ARM, lab.identity())
    link.until(30)
    require(link.received and link.received[-1][3].checked().state == "ACTIVE",
            "missed host slot for ARM acknowledgement")
    start = lab.now
    count = 20
    last = start + 20 * (count - 1)
    targets = [start + i * 20 + lead for i in range(count)]
    # Alternate commands and queries on the uplink. TLM1 replies can still be
    # in flight at the next command slot. Commands are preplanned, not based
    # on any response that is still in transit.
    for i in range(count + 6):
        t = start + 20 * i
        link.until(t)
        if i < count:
            link.send(BATCH, _point(lab, lead, i), (0, 400, 950, 4000)[i % 4], 300)
        elif t == last + 60:
            # The previous queue has drained. This would meet the minimum
            # lead at send time but reaches the MCU with only 15 ms left.
            link.send(BATCH, _point(lab, 20, i))
        link.until(t + 10)
        stalled = t == last + 60
        link.send(GET_STATE, REQUEST, (0, 600, 3100, 4400)[i % 4],
                  10_100 if stalled else (0, 500, 1600, 3500)[i % 4])
    link.until(last + 145)
    require(link.pending is None, "undelivered host response")

    depths, delays, ages, applied = [], [], [], []
    accepted = []
    last_sweep = 0
    stale_age = late_lead = first_fault = None
    for kind, sent, received, status, snap in link.received[1:]:
        if kind == BATCH:
            if sent <= last:
                require(status.checked().state == "ACTIVE", "command not accepted")
                accepted.append(sent + lead)
                depths.append(status.queued)
                delays.append(status.now - sent)
            else:
                late_lead = sent + 20 - status.now
                require(status.result == "TIME" and status.state == "ACTIVE",
                        "late command was not rejected")
        else:
            require(snap.sweep > last_sweep, "reused timed snapshot")
            last_sweep = snap.sweep
            age = max(a.age_us for a in snap.axes) + (received - status.now) * 1000
            if sent == last + 70:
                try:
                    snap.checked()
                except ProtocolError as exc:
                    require("stale" in str(exc) and age > 40_000, "unexpected TLM1 failure")
                    stale_age = age
                else:
                    raise RuntimeError("stalled reply passed freshness check")
            elif status.state == "FAULT":
                require(status.fault == "WATCHDOG", "unexpected timed fault")
                if first_fault is None:
                    first_fault = status.now
            else:
                snap.checked()
                ages.append(age)
        # Compare against the time of MCU serialization, never host receipt.
        due = [at for at in accepted if at <= status.now]
        require(status.queued == len(accepted) - len(due), "unexpected queue depth")
        require(status.applied == (due[-1] if due else 0), "wrong apply timestamp")
        if status.applied and (not applied or applied[-1] != status.applied):
            applied.append(status.applied)
    require(accepted == applied == targets, "missing scheduled point")
    require(len(ages) >= count and stale_age and late_lead == 15, "missing link checks")
    cutoff = last + delays[-1] + 100
    require(first_fault is not None and cutoff <= first_fault < cutoff + 20,
            "reads or a rejected command extended the watchdog")
    require(link.moving and link.moving[-1] + TICK_MS == cutoff and
            not any(lab.plant.last_speeds), "drive command missed the silence cutoff")
    return dict(lookahead_ms=lead, commands=count, batch_delivery_ms=delays,
                ack_depths=depths, applied_ms=applied, fresh_snapshots=len(ages),
                oldest_received_us=max(ages), rejected_stale_age_us=stale_age,
                rejected_command_lead_ms=late_lead, last_command_received_ms=last + delays[-1],
                first_zero_after_motion_ms=cutoff, first_watchdog_reply_sent_ms=first_fault)


def run(profile, library, geometry, events):
    """Repeatable evidence for the PC library or the emulated Cortex-M4 ELF."""
    return dict(tick_ms=TICK_MS, period_ms=20, measured=False,
                trials=[_trial(profile, library, geometry, events, lead) for lead in (40, 60)])
