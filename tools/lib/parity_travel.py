"""Check delivered lidar observations on the simulated fixed-body travel path."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from home_robot_tasks.navigation_trial import swept_path_obstacle
from so101_arm_bridge.wire import ProtocolError


class TravelCheck:
    """Wrap the delivered sensor source and the existing joint preflight.

    SimSensors has already masked self returns. The fixed projection excludes
    arms. A single scan plane cannot certify the scene or the braking distance.
    """
    def __init__(self, source, check, age_ms):
        body = json.loads((Path(__file__).resolve().parents[2]/
                           "config/home_assistant/navigation_body.fixed.json").read_text())
        self.footprint = body["footprint_xy_m"]
        self.margin = body["clearance_m"]
        self.source,self.check,self.age = source,check,age_ms
        self.stamp = self.points = None

    def close(self):
        self.source.close()

    def set_enabled(self,name,enabled):
        self.source.set_enabled(name,enabled)

    def __call__(self, now):
        frames = self.source(now)
        if "lidar" in frames:
            stamp,scan = frames["lidar"]
            self.points = scan_points(scan)
            self.stamp = stamp
        return frames

    def preflight(self,anchor,points,**kwargs):
        self.guard(anchor,points,kwargs["now_ms"])
        self.check(anchor,points,**kwargs)

    def guard(self,anchor,points,now):
        twists = [anchor[14:17],*(p.target[14:17] for p in points)]
        if not any(any(row) for row in twists):
            return
        if self.stamp is None or not 0<=now-self.stamp<self.age or not len(self.points):
            raise ProtocolError("travel without a usable lidar scan")
        # Cover the committed path and 0.5 s of the final twist. A hit
        # triggers immediate STOP, even if a previous plan was accepted.
        path = [(0.,0.,0.)]
        x = y = yaw = 0.
        for u,v,w in [*twists,*([twists[-1]]*25)]:
            c,s = math.cos(yaw+.01*w),math.sin(yaw+.01*w)
            x,y,yaw = x+.02*(c*u-s*v),y+.02*(s*u+c*v),yaw+.02*w
            path.append((x,y,yaw))
        # A tiny mask around the base origin keeps external returns inside
        # the nominal body projection visible. The simulator removes self hits.
        if swept_path_obstacle(self.points,path,footprint=self.footprint,margin=self.margin,
                               self_mask=((-1e-6,-1e-6),(1e-6,-1e-6),(0.,1e-6))):
            raise ProtocolError("lidar obstacle in base travel envelope")


def scan_points(scan):
    """Transform valid reported distances with nominal extrinsics only."""
    ranges,valid = np.asarray(scan["ranges_m"]),np.asarray(scan["valid"])
    transform = np.asarray(scan["base_from_lidar"])
    if (scan["frame_id"]!="lidar_a" or ranges.shape!=(360,) or valid.shape!=(360,) or
            valid.dtype!=np.bool_ or transform.shape!=(4,4) or not np.isfinite(transform).all() or
            not math.isfinite(scan["angle_min_rad"]) or
            not math.isclose(scan["angle_increment_rad"],math.tau/360,rel_tol=1e-6)):
        raise ProtocolError("unexpected lidar geometry")
    distances = ranges[valid]
    if (not np.isfinite(distances).all() or (distances<scan["range_min_m"]).any() or
            (distances>scan["range_max_m"]).any()):
        raise ProtocolError("invalid lidar range")
    angles = scan["angle_min_rad"]+np.flatnonzero(valid)*scan["angle_increment_rad"]
    local = np.column_stack((distances*np.cos(angles),distances*np.sin(angles)))
    return local@transform[:2,:2].T+transform[:2,3]
