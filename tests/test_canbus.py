import struct
import time
from unittest.mock import MagicMock

import pytest
from sorel_canbus import (
    SorelCanBus, ScbiId, ScbiProg, ScbiMsg, DlgFunc, HccFunc, CtrFunc,
    SensorType, RelayMode, OverviewType, SENSOR_OVERFLOW, AirInPipeDetector,
)


class FakeCanMsg:
    def __init__(self, arb_id: int, data: bytes):
        self.arbitration_id = arb_id
        self.data = data
        self.dlc = len(data)


def _make_can_id(prog: int, client: int, func: int, prot: int = 0, msg: int = 2) -> int:
    """Build a CAN arbitration ID from SCBI fields (little-endian struct)."""
    flags = (prot & 0x07) | ((msg & 0x03) << 3)
    return struct.unpack("<I", bytes([prog, client, func, flags]))[0]


class TestScbiId:
    def test_decode_datalogger_sensor(self):
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)
        sid = ScbiId.from_can_id(can_id)
        assert sid.prog == ScbiProg.DATALOGGER
        assert sid.func == DlgFunc.SENSOR
        assert sid.msg == ScbiMsg.RESPONSE
        assert sid.prog_name == "DATALOGGER"
        assert sid.func_name == "SENSOR"
        assert sid.msg_name == "RESPONSE"

    def test_decode_hcc(self):
        can_id = _make_can_id(ScbiProg.HCC, 0x16, HccFunc.HC_STATE1, msg=ScbiMsg.RESPONSE)
        sid = ScbiId.from_can_id(can_id)
        assert sid.prog == ScbiProg.HCC
        assert sid.func_name == "HC_STATE1"

    def test_decode_controller(self):
        can_id = _make_can_id(ScbiProg.CONTROLLER, 0x00, CtrFunc.I_AM_HERE, msg=ScbiMsg.RESPONSE)
        sid = ScbiId.from_can_id(can_id)
        assert sid.prog == ScbiProg.CONTROLLER
        assert sid.func_name == "I_AM_HERE"

    def test_unknown_prog(self):
        can_id = _make_can_id(0xAA, 0x00, 0x00)
        sid = ScbiId.from_can_id(can_id)
        assert "UNKNOWN" in sid.prog_name


class TestSensorDecode:
    def _make_bus(self):
        bus = SorelCanBus(serial_port="/dev/null", sensor_names={0: "Kaltwasser", 6: "Warmwasser"})
        return bus

    def test_temperature_sensor(self):
        bus = self._make_bus()
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)
        # Sensor ID=6, value=300 (30.0°C), type=0, subtype=0
        data = struct.pack("<BhBB", 6, 300, 0, 0)
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.category == "sensor"
        assert decoded.topic == "ltdc/DLG_SENSOR/Warmwasser"
        assert decoded.value == 30.0
        assert decoded.details["sensor_id"] == 6

    def test_overflow_sensor(self):
        bus = self._make_bus()
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)
        # Overflow value: 32760 = SENSOR_OVERFLOW * 10
        data = struct.pack("<BhBB", 2, 32760, 0, 0)
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.category == "sensor_overflow"

    def test_unknown_sensor_id(self):
        bus = self._make_bus()
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)
        data = struct.pack("<BhBB", 99, 250, 0, 0)
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.details["name"] == "99"
        assert decoded.topic == "ltdc/DLG_SENSOR/99"


class TestRelayDecode:
    def test_switched_relay(self):
        bus = SorelCanBus(serial_port="/dev/null", )
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.RELAY, msg=ScbiMsg.RESPONSE)
        # relay_id=0, mode=SWITCHED, value=255, exfunc=[0,0]
        data = bytes([0, RelayMode.SWITCHED, 255, 0, 0])
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.category == "relay"
        assert decoded.topic == "ltdc/DLG_RELAY/0/switched"
        assert decoded.value == 255

    def test_pwm_relay(self):
        bus = SorelCanBus(serial_port="/dev/null", )
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.RELAY, msg=ScbiMsg.RESPONSE)
        data = bytes([3, RelayMode.PWM, 128, 0, 0])
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.topic == "ltdc/DLG_RELAY/3/pwm"
        assert decoded.value == 128


class TestOverviewDecode:
    def test_overview_total(self):
        bus = SorelCanBus(serial_port="/dev/null", )
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.OVERVIEW, msg=ScbiMsg.RESPONSE)
        # type=TOTAL(5) in bits[7:5], idx=0 in bits[4:0] → flags = 5<<5 | 0 = 0xA0
        flags = (OverviewType.TOTAL << 5) | 0  # idx=0
        data = struct.pack("<BBHI", flags, 0, 1000, 12448)
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.category == "overview"
        assert decoded.topic == "ltdc/DLG_OVERVIEW/gesamt"


class TestHccDecode:
    def test_heat_request(self):
        bus = SorelCanBus(serial_port="/dev/null", )
        can_id = _make_can_id(ScbiProg.HCC, 0x16, HccFunc.HEATREQUEST, msg=ScbiMsg.RESPONSE)
        # raw_temp=128 → 50°C, heatsource=0 (conventional)
        data = bytes([128, 0])
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.category == "hcc"
        assert decoded.topic == "ltdc/HCC/heatrequest"
        assert decoded.details["heatsource"] == "conventional"
        assert decoded.details["temp_request"] == 50

    def test_hc_state1(self):
        bus = SorelCanBus(serial_port="/dev/null", )
        can_id = _make_can_id(ScbiProg.HCC, 0x16, HccFunc.HC_STATE1, msg=ScbiMsg.RESPONSE)
        data = bytes([1, 0x02, 128, 120, 200])
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.details["circuit"] == 1
        assert decoded.details["temp_flow_set"] == 50
        assert decoded.details["temp_storage"] > 0


class TestControllerDecode:
    def test_i_am_here(self):
        bus = SorelCanBus(serial_port="/dev/null", )
        can_id = _make_can_id(ScbiProg.CONTROLLER, 0x00, CtrFunc.I_AM_HERE, msg=ScbiMsg.RESPONSE)
        data = bytes([0x16, 0x00, 0xBE, 0x02, 0, 0, 0, 0])
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)

        assert decoded.decoded
        assert decoded.details["oem_id"] == 0xBE


class TestPublish:
    def test_publishes_to_on_update_callback(self):
        callback = MagicMock()
        bus = SorelCanBus(serial_port="/dev/null", on_update=callback, sensor_names={6: "Warmwasser"})
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)
        data = struct.pack("<BhBB", 6, 300, 0, 0)
        msg = FakeCanMsg(can_id, data)
        decoded = bus._decode(msg)
        bus._publish(decoded)

        callback.assert_called_once()
        args = callback.call_args[0]
        assert args[0] == "sensor"
        assert args[1] == "ltdc/DLG_SENSOR/Warmwasser"
        assert args[2] == 30.0


class TestStats:
    def test_stats_tracking(self):
        bus = SorelCanBus(serial_port="/dev/null",sensor_names={0: "Test"})
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)

        # Known sensor
        data = struct.pack("<BhBB", 0, 250, 0, 0)
        bus._decode(FakeCanMsg(can_id, data))

        # Unknown prog
        unk_id = _make_can_id(0xFE, 0x00, 0x00, msg=ScbiMsg.RESPONSE)
        bus._decode(FakeCanMsg(unk_id, b"\x00"))

        stats = bus.get_stats()
        assert stats["total"] == 2
        assert stats["decoded"] == 1
        assert stats["unknown"] == 1

    def test_unknown_buffer(self):
        bus = SorelCanBus(serial_port="/dev/null",unknown_buffer_size=5)
        unk_id = _make_can_id(0xFE, 0x00, 0x00, msg=ScbiMsg.RESPONSE)
        for i in range(10):
            bus._decode(FakeCanMsg(unk_id, bytes([i])))

        unknowns = bus.get_unknown_messages()
        assert len(unknowns) == 5

    def test_sensor_values_map(self):
        bus = SorelCanBus(serial_port="/dev/null",sensor_names={6: "Warmwasser"})
        can_id = _make_can_id(ScbiProg.DATALOGGER, 0x16, DlgFunc.SENSOR, msg=ScbiMsg.RESPONSE)
        data = struct.pack("<BhBB", 6, 295, 0, 0)
        bus._decode(FakeCanMsg(can_id, data))

        vals = bus.get_sensor_values()
        assert vals["Warmwasser"] == 29.5


class TestAirInPipeDetector:
    def test_no_alert_when_cold(self):
        d = AirInPipeDetector()
        now = time.time()
        d.update_warmwater(now, 30.0)
        d.update_warmwater(now + 1, 25.0)
        d.update_pump_pwm(100)
        assert d.check() is None  # below min_active_temp

    def test_no_alert_normal_operation(self):
        d = AirInPipeDetector()
        now = time.time()
        d.update_pump_pwm(100)
        for i in range(10):
            d.update_warmwater(now + i, 55.0 + i)  # steadily rising
        assert d.check() is None

    def test_alert_on_sudden_drop(self):
        d = AirInPipeDetector(temp_drop_threshold=10.0, time_window=5.0, min_active_temp=50.0, cooldown=0)
        now = time.time()
        d.update_pump_pwm(150)
        d.update_warmwater(now, 65.0)
        d.update_warmwater(now + 1, 63.0)
        d.update_warmwater(now + 2, 50.0)  # 15°C drop in 2s
        alert = d.check()
        assert alert is not None
        assert alert["temp_drop"] == 15.0
        assert alert["from_temp"] == 65.0
        assert alert["to_temp"] == 50.0
        assert alert["pump_pwm"] == 150

    def test_no_alert_pump_off(self):
        d = AirInPipeDetector(temp_drop_threshold=10.0, cooldown=0)
        now = time.time()
        d.update_pump_pwm(0)  # pump is off
        d.update_warmwater(now, 65.0)
        d.update_warmwater(now + 2, 50.0)
        assert d.check() is None  # pump not running, normal cooldown

    def test_cooldown_prevents_spam(self):
        d = AirInPipeDetector(temp_drop_threshold=10.0, time_window=5.0, min_active_temp=50.0, cooldown=120.0)
        now = time.time()
        d.update_pump_pwm(200)
        d.update_warmwater(now, 65.0)
        d.update_warmwater(now + 1, 60.0)
        d.update_warmwater(now + 2, 50.0)
        alert1 = d.check()
        assert alert1 is not None  # first alert

        d.update_warmwater(now + 10, 65.0)
        d.update_warmwater(now + 11, 60.0)
        d.update_warmwater(now + 12, 50.0)
        assert d.check() is None  # cooldown active (now+12 - now+2 = 10s < 120s)

    def test_alert_again_after_cooldown(self):
        d = AirInPipeDetector(temp_drop_threshold=10.0, time_window=5.0, min_active_temp=50.0, cooldown=5.0)
        now = time.time()
        d.update_pump_pwm(200)
        d.update_warmwater(now, 65.0)
        d.update_warmwater(now + 1, 60.0)
        d.update_warmwater(now + 2, 50.0)
        assert d.check() is not None

        d.update_warmwater(now + 10, 65.0)
        d.update_warmwater(now + 11, 60.0)
        d.update_warmwater(now + 12, 50.0)
        assert d.check() is not None  # cooldown expired (now+12 - now+2 = 10s > 5s)
