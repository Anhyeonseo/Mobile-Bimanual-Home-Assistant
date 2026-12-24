"""Wire-delay model for a single 20 ms producer/consumer cycle.

Send the action on the first half, capture TLM1 at midcycle, deliver by the
end. The actual hardware must independently demonstrate these slot bounds.
"""
from collections import deque

from so101_arm_bridge.motor_feedback import REQUEST, ReplyStream, parse_snapshot
from so101_arm_bridge.sil_protocol import BATCH, GET_STATE, Status, batch_payload, encode
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from .feedback_timing import _delay_ms


class DelayedLab(WholeBodyLab):
    # TLM1 captured ten milliseconds before the deadline will only report
    # an application at that deadline on the following control cycle.
    final_receipt_ms = 20

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.index = 0
        self.reader = ReplyStream()
        self.drop_reply = False
        self.late_reply = False
        self.delays = deque(maxlen=1024)

    def arm(self):
        # Align the query slot with a completed sweep. Startup and emergency
        # STOP use the direct simulation link, unlike steady-state commands.
        self.advance(10)
        return super().arm()

    def _receive(self, data):
        frames = [f for k in range(0,len(data),64) for f in self.reader.feed(data[k:k+64])]
        if len(frames)!=1 or self.reader.overflow:
            raise ProtocolError("missing or incomplete serial response")
        return frames[0]

    def batch(self, points, deadline):
        self.sequence += 1
        data = batch_payload(self.identity(), points, deadline, self.plant.to_wire)
        wire = encode(BATCH,self.sequence,self.now,data)
        # 130 B take about 1.41 ms. Allow 0..3.2 ms of added jitter,
        # then wait for one 5 ms controller boundary.
        tx = (0,400,950,3200)[self.index%4]
        elapsed = _delay_ms(len(wire),self.profile.host_baud,tx)
        self.advance(elapsed)
        raw = self.exchange(wire)
        ack = Status.parse(self._receive(raw),self.sequence)
        if ((ack.boot,ack.session,ack.epoch,ack.crc,ack.now) !=
                (self.boot,self.session,self.epoch,self.profile.crc32,self.now)):
            raise ProtocolError("foreign batch acknowledgement")
        self.advance(_delay_ms(len(raw),self.profile.host_baud,300))
        self.delays.append(dict(transmit_us=tx,command_delivery_ms=elapsed))
        self.index += 1
        return ack

    def observe_at(self,end_ms):
        # The GET_STATE request is prepared in advance and its short uplink
        # overlaps the command ACK on this full-duplex simulated host link.
        if self.now>end_ms-10:
            raise ProtocolError("missed telemetry slot")
        self.advance(end_ms-10-self.now)
        self.sequence += 1
        raw = self.exchange(encode(GET_STATE,self.sequence,self.now-5,REQUEST))
        if self.drop_reply:
            # Silence is only detectable at the receive deadline. Computing
            # the wire time for zero bytes would move the next poll off phase.
            self.advance(end_ms-self.now)
            raise ProtocolError("telemetry response timeout")
        delay = 10100 if self.late_reply else (0,500,1600,3500)[self.index%4]
        self.advance(_delay_ms(len(raw),self.profile.host_baud,delay))
        raw = self._receive(raw)
        snap = parse_snapshot(raw,self.sequence,self.profile,boot=self.boot,
                              session=self.session,epoch=self.epoch,now=self.now)
        if self.now!=end_ms:
            raise ProtocolError("missed telemetry delivery")
        return snap
