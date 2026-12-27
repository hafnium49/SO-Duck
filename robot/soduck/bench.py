"""Stage 2 with the unpowered legs restrained at the study hub and no park pad."""

import numpy as np

from . import config
from .hwi import HWI
from .modes import StoredSet
from .motions import Motion


def arm_paths(stored, arm):
    """A reach solved with moving legs needs a new check with the fixture holding them still."""
    legs = stored.hub[:10]
    if not np.allclose(legs, arm.legs, rtol=0, atol=5.1e-6):
        raise ValueError("study hub differs from the guard's reference legs")
    arm.set_stance(legs)
    hub = stored.hub[10:]
    if not arm.check(hub, 0., *arm.fk(hub))[0]:
        raise ValueError("study hub fails the fixture guard")
    closed = (0., 0.)
    paths = {}
    for key, motion in stored.library.items():
        if key == "hub_to_park" or motion.jaw != closed or motion.jaw_path is not None:
            continue
        path = motion.postures.copy()
        path[:, :10] = legs
        previous = hub
        for q in path[:, 10:]:
            dq = np.r_[q - previous, 0.]
            if not arm.check(q, 0., *arm.fk(q), dq=dq)[0]:
                break
            previous = q
        else:
            paths[key] = Motion(path, speed=motion.speed, name=motion.name, through=True, jaw=closed, start_jaw=closed, end_jaw=closed)
    return StoredSet(paths, stored.hub, stored.park, closed)


class ArmBus:
    """Allow presence probes, but never write to a leg, even via an inherited HWI method."""

    def __init__(self, bus):
        self._bus = bus
        self.ping = bus.ping
        self.read_register, self.read_each = bus.read_register, bus.read_each
        self.read_state, self.read_twice, self.stats, self.wait_out = bus.read_state, bus.read_twice, bus.stats, bus.wait_out

    patient = property(lambda self: self._bus.patient, lambda self, value: setattr(self._bus, "patient", value))
    port_error = property(lambda self: self._bus.port_error)

    def sync_write(self, name, values):
        if not set(values) <= set(config.ARM_IDS.values()):
            raise ValueError("stage 2 only writes arm IDs")
        if values:
            self._bus.sync_write(name, values)


class ArmOnly(HWI):
    fixture = "study"

    def __init__(self, bus, saved, legs):
        super().__init__(duck_config=saved, bus=ArmBus(bus))
        self.ids = list(config.ARM_IDS.values())
        self.fixed = np.array(legs, float)

    def posture16(self):
        if self.missing or not all(i in self.state for i in self.ids):
            return None
        q = [self._arm_angle(n, self.state[config.ARM_IDS[n]]["position"]) for n in config.ARM]
        return np.r_[self.fixed, q]
