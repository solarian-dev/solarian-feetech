import math

import pytest

from solarian.core.configs import ActuatorConfig
from solarian.core.data import SpeedData
from solarian_feetech import bus as bus_module
from solarian_feetech.actuator import FeetechServo
from solarian_feetech.bus import FeetechBus


@pytest.fixture
def bus(monkeypatch):
    wheel = FeetechServo(ActuatorConfig(id=7, model="sts3215", mode="range_m100_100"))
    feetech = FeetechBus("/dev/null", {"wheel": wheel}, {})
    written = {}
    monkeypatch.setattr(
        feetech.bus, "sync_write", lambda name, values, normalize: written.update({name: dict(values)})
    )
    monkeypatch.setattr(bus_module, "grouped_sync_read", lambda *a, **k: {"wheel": -1024})
    feetech.written = written
    return feetech


def test_normalized_speed_is_rad_per_second(bus):
    bus.write({"wheel": SpeedData(value=math.pi)})
    assert bus.written["Goal_Velocity"] == {"wheel": 2048}
    assert bus.read(SpeedData, ["wheel"])["wheel"] == pytest.approx(-math.pi / 2)


def test_raw_speed_is_counts(bus):
    bus.write({"wheel": SpeedData(value=300)}, normalize=False)
    assert bus.written["Goal_Velocity"] == {"wheel": 300}
    assert bus.read(SpeedData, ["wheel"], normalize=False)["wheel"] == -1024
