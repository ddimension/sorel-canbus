import asyncio
import logging
import os
import struct
import time
from collections import deque
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional

import serial

log = logging.getLogger(__name__)


# --- SCBI Protocol Definitions (from SOREL CAN Bus Interface) ---

class ScbiProg(IntEnum):
    CONTROLLER = 0x0B
    DATALOGGER = 0x80
    REMOTESENSOR = 0x83
    NAMEDSENSORS = 0x84
    HCC = 0x85
    AVAILRES = 0x8C
    PARAMSYNC = 0x90
    ROOMSYNC = 0x91
    MSGLOG = 0x94
    CBCS = 0x95

class ScbiMsg(IntEnum):
    REQUEST = 0x00
    RESERVE = 0x01
    RESPONSE = 0x02
    ERROR = 0x03

class DlgFunc(IntEnum):
    UNDEFINED = 0x00
    SENSOR = 0x01
    RELAY = 0x02
    HYDRAULIC_PROGRAM = 0x03
    ERROR_MESSAGE = 0x04
    PARAM_MONITORING = 0x05
    STATISTIC = 0x06
    OVERVIEW = 0x07
    HYDRAULIC_CONFIG = 0x08

class SensorType(IntEnum):
    UNKNOWN = 0x00
    FLOW = 0x01
    RELPRESSURE = 0x02
    DIFFPRESSURE = 0x03
    TEMPERATURE = 0x04
    HUMIDITY = 0x05
    ROOM_WHEEL = 0x06
    ROOM_SWITCH = 0x07

class RelayMode(IntEnum):
    SWITCHED = 0x00
    PHASE = 0x01
    PWM = 0x02
    VOLTAGE = 0x03

class OverviewType(IntEnum):
    DAYS = 0x01
    WEEKS = 0x02
    MONTHS = 0x03
    YEARS = 0x04
    TOTAL = 0x05
    STATUS = 0x06

class HccFunc(IntEnum):
    HEATREQUEST = 0x00
    HC_STATE1 = 0x01
    HC_STATE2 = 0x02
    HC_STATE3 = 0x03
    HC_STATE4 = 0x04

class CtrFunc(IntEnum):
    HAS_ANYBODY = 0x00
    I_AM_HERE = 0x01
    GET_CTR_ID = 0x02
    GET_PROGRAMS = 0x03
    ADD_PROGRAM = 0x04
    REMOVE_PROGRAM = 0x05
    GET_DATETIME = 0x06
    SET_DATETIME = 0x07
    I_AM_RESET = 0x08
    DLG_TEST = 0x09


BYTE2TEMP = lambda x: (x * 100) // 255
SENSOR_OVERFLOW = 3276  # 0x7FEC/10, means sensor not connected


# --- SCBI Frame Parser ---

@dataclass
class ScbiId:
    prog: int
    client: int
    func: int
    prot: int
    msg: int
    raw_id: int = 0

    @classmethod
    def from_can_id(cls, can_id: int) -> "ScbiId":
        b = can_id.to_bytes(4, "little")
        return cls(
            prog=b[0],
            client=b[1],
            func=b[2],
            prot=b[3] & 0x07,
            msg=(b[3] >> 3) & 0x03,
            raw_id=can_id,
        )

    @property
    def prog_name(self) -> str:
        try:
            return ScbiProg(self.prog).name
        except ValueError:
            return f"UNKNOWN_0x{self.prog:02X}"

    @property
    def msg_name(self) -> str:
        try:
            return ScbiMsg(self.msg).name
        except ValueError:
            return f"MSG_{self.msg}"

    @property
    def func_name(self) -> str:
        if self.prog == ScbiProg.DATALOGGER:
            try:
                return DlgFunc(self.func).name
            except ValueError:
                pass
        elif self.prog == ScbiProg.HCC:
            try:
                return HccFunc(self.func).name
            except ValueError:
                pass
        elif self.prog == ScbiProg.CONTROLLER:
            try:
                return CtrFunc(self.func).name
            except ValueError:
                pass
        return f"FUNC_0x{self.func:02X}"


@dataclass
class DecodedMessage:
    timestamp: float
    scbi_id: ScbiId
    raw_data: bytes
    decoded: bool = False
    category: str = "unknown"
    topic: str = ""
    value: object = None
    details: dict = field(default_factory=dict)

    def to_json(self) -> dict:
        return {
            "ts": self.timestamp,
            "can_id": f"0x{self.scbi_id.raw_id:08X}",
            "prog": self.scbi_id.prog_name,
            "client": f"0x{self.scbi_id.client:02X}",
            "func": self.scbi_id.func_name,
            "msg_type": self.scbi_id.msg_name,
            "raw": self.raw_data.hex(),
            "decoded": self.decoded,
            "category": self.category,
            "topic": self.topic,
            "value": self.value,
            "details": self.details,
        }


# --- Sensor Name Registry ---

# Known sensor mappings from the running can-ltdc-logger
SENSOR_NAMES = {
    # (sensor_id, approximate_temp_range_or_type): name
    # These will be auto-learned, but we seed with known ones
}

OVERVIEW_NAMES = {
    OverviewType.DAYS: "tag",
    OverviewType.WEEKS: "woche",
    OverviewType.MONTHS: "monat",
    OverviewType.YEARS: "jahr",
    OverviewType.TOTAL: "gesamt",
}

RELAY_MODE_NAMES = {
    RelayMode.SWITCHED: "switched",
    RelayMode.PHASE: "phase",
    RelayMode.PWM: "pwm",
    RelayMode.VOLTAGE: "voltage",
}


class AirInPipeDetector:
    """Detects air in hot water pipes by monitoring sudden temperature drops
    while the pump is actively running."""

    def __init__(self, temp_drop_threshold: float = 10.0, time_window: float = 5.0,
                 min_active_temp: float = 50.0, cooldown: float = 120.0):
        self.temp_drop_threshold = temp_drop_threshold
        self.time_window = time_window
        self.min_active_temp = min_active_temp
        self.cooldown = cooldown

        self._warmwater_history: deque = deque(maxlen=50)  # (timestamp, temp)
        self._pump_pwm: int = 0
        self._last_alert_ts: float = 0.0

    def update_warmwater(self, timestamp: float, temp: float):
        self._warmwater_history.append((timestamp, temp))

    def update_pump_pwm(self, value: int):
        self._pump_pwm = value

    def check(self) -> Optional[dict]:
        if len(self._warmwater_history) < 3:
            return None

        now = self._warmwater_history[-1][0]
        current_temp = self._warmwater_history[-1][1]

        # Find max temp within time window
        max_recent_temp = current_temp
        for ts, temp in self._warmwater_history:
            if now - ts <= self.time_window:
                max_recent_temp = max(max_recent_temp, temp)

        drop = max_recent_temp - current_temp

        if (drop >= self.temp_drop_threshold
                and max_recent_temp >= self.min_active_temp
                and self._pump_pwm > 10
                and now - self._last_alert_ts > self.cooldown):
            self._last_alert_ts = now
            return {
                "temp_drop": drop,
                "from_temp": max_recent_temp,
                "to_temp": current_temp,
                "pump_pwm": self._pump_pwm,
            }
        return None


class SorelCanBus:
    """SOREL SCBI CAN bus listener with USB hotplug resilience.

    Uses python-can slcan interface to talk directly to USBtin via serial.
    No kernel slcan module, no slcan_attach/slcand needed.
    """

    def __init__(self, serial_port: str, bitrate: int = 250000,
                 tty_baudrate: int = 115200, reconnect_delay: float = 5.0,
                 on_update=None,
                 sensor_names: Optional[dict] = None, unknown_buffer_size: int = 1000):
        self.serial_port = serial_port
        self.bitrate = bitrate
        self.tty_baudrate = tty_baudrate
        self.reconnect_delay = reconnect_delay
        self.on_update = on_update  # callback(category, topic, value, details)
        self._running = False
        self._bus = None
        self._stats = {"total": 0, "decoded": 0, "unknown": 0, "errors": 0}
        self._unknown_messages: deque = deque(maxlen=unknown_buffer_size)
        self._last_values: dict[str, tuple[float, object]] = {}
        self._air_detector = AirInPipeDetector()

        self._sensor_names: dict[int, str] = sensor_names or {
            0: "Kaltwasser",
            1: "Zirkulation",
            6: "Warmwasser",
            7: "Durchfluss_VFS",
        }
        self._sensor_values: dict[int, float] = {}
        self._seen_unknown: set = set()

    def _open_bus(self) -> bool:
        """Open slcan bus via python-can. Returns True on success."""
        try:
            import can
            self._bus = can.Bus(
                interface="slcan",
                channel=self.serial_port,
                bitrate=self.bitrate,
                tty_baudrate=self.tty_baudrate,
                sleep_after_open=2,
            )
            return True
        except Exception as e:
            log.error("Failed to open CAN on %s: %s", self.serial_port, e)
            self._bus = None
            return False

    def _close_bus(self):
        if self._bus:
            try:
                self._bus.shutdown()
            except Exception:
                pass
            self._bus = None

    async def start(self):
        self._running = True
        log.info("Starting SOREL CAN bus listener on %s", self.serial_port)

        while self._running:
            if not os.path.exists(self.serial_port):
                log.warning("CAN USB device %s not found, waiting...", self.serial_port)
                await asyncio.sleep(self.reconnect_delay)
                continue

            if not await asyncio.to_thread(self._open_bus):
                await asyncio.sleep(self.reconnect_delay)
                continue

            log.info("CAN bus connected on %s (%d bps)", self.serial_port, self.bitrate)

            try:
                await self._read_loop()
            except asyncio.CancelledError:
                break
            except Exception as e:
                log.error("CAN bus error: %s", e)
                self._stats["errors"] += 1

            await asyncio.to_thread(self._close_bus)
            if self._running:
                log.info("CAN bus reconnecting in %.0fs...", self.reconnect_delay)
                await asyncio.sleep(self.reconnect_delay)

    async def _read_loop(self):
        loop = asyncio.get_event_loop()
        while self._running and self._bus is not None:
            try:
                msg = await loop.run_in_executor(None, self._read_message)
                if msg:
                    decoded = self._decode(msg)
                    self._publish(decoded)
                    self._log_message(decoded)
                    await self._check_anomalies(decoded)
            except (OSError, serial.SerialException) as e:
                log.warning("CAN bus USB disconnect: %s", e)
                break
            except Exception as e:
                log.error("CAN bus read error: %s", e)
                self._stats["errors"] += 1
                await asyncio.sleep(1)

    def _read_message(self):
        if self._bus is None:
            return None
        return self._bus.recv(timeout=1.0)

    async def stop(self):
        self._running = False
        await asyncio.to_thread(self._close_bus)
        log.info("CAN bus stopped. Stats: %s", self._stats)

    def _decode(self, msg) -> DecodedMessage:
        self._stats["total"] += 1
        scbi_id = ScbiId.from_can_id(msg.arbitration_id)
        decoded = DecodedMessage(
            timestamp=time.time(),
            scbi_id=scbi_id,
            raw_data=bytes(msg.data[:msg.dlc]),
        )

        if scbi_id.msg == ScbiMsg.ERROR:
            decoded.category = "error"
            decoded.details = {"error": "CAN error frame"}
            self._stats["errors"] += 1
            return decoded

        if scbi_id.prog == ScbiProg.DATALOGGER and scbi_id.msg == ScbiMsg.RESPONSE:
            self._decode_datalogger(decoded)
        elif scbi_id.prog == ScbiProg.HCC:
            self._decode_hcc(decoded)
        elif scbi_id.prog == ScbiProg.CONTROLLER:
            self._decode_controller(decoded)
        else:
            decoded.category = "unknown_prog"
            decoded.details = {"prog": scbi_id.prog_name}

        if not decoded.decoded:
            self._stats["unknown"] += 1
            self._unknown_messages.append(decoded)
        else:
            self._stats["decoded"] += 1

        return decoded

    def _decode_datalogger(self, msg: DecodedMessage):
        func = msg.scbi_id.func
        data = msg.raw_data

        if func == DlgFunc.SENSOR and len(data) >= 3:
            self._decode_sensor(msg, data)
        elif func == DlgFunc.RELAY and len(data) >= 3:
            self._decode_relay(msg, data)
        elif func == DlgFunc.OVERVIEW and len(data) >= 7:
            self._decode_overview(msg, data)
        elif func == DlgFunc.STATISTIC and len(data) >= 2:
            self._decode_statistic(msg, data)
        else:
            msg.category = "datalogger_unsupported"
            msg.details = {"func": msg.scbi_id.func_name, "data_len": len(data)}

    def _decode_sensor(self, msg: DecodedMessage, data: bytes):
        sensor_id = data[0]
        value_raw = struct.unpack_from("<h", data, 1)[0]
        sensor_type = data[3] if len(data) > 3 else 0
        subtype = data[4] if len(data) > 4 else 0

        value = value_raw / 10.0

        # Check for overflow (sensor not connected)
        if abs(value - SENSOR_OVERFLOW) < 1:
            msg.decoded = True
            msg.category = "sensor_overflow"
            msg.details = {"sensor_id": sensor_id, "raw": value_raw}
            return

        name = self._sensor_names.get(sensor_id, str(sensor_id))
        self._sensor_values[sensor_id] = value

        try:
            type_name = SensorType(sensor_type).name.lower()
        except ValueError:
            type_name = f"type_{sensor_type}"

        msg.decoded = True
        msg.category = "sensor"
        msg.topic = f"ltdc/DLG_SENSOR/{name}"
        msg.value = value
        msg.details = {
            "sensor_id": sensor_id,
            "name": name,
            "value": value,
            "unit": "°C" if sensor_type in (0, SensorType.TEMPERATURE) else "",
            "sensor_type": type_name,
            "subtype": subtype,
        }

        # Feed air-in-pipe detector with Warmwasser temperature (sensor 6)
        if sensor_id == 6:
            self._air_detector.update_warmwater(msg.timestamp, value)

    def _decode_relay(self, msg: DecodedMessage, data: bytes):
        relay_id = data[0]
        mode = data[1]
        value = data[2]
        exfunc = list(data[3:5]) if len(data) >= 5 else []

        try:
            mode_name = RelayMode(mode).name.lower()
        except ValueError:
            mode_name = f"mode_{mode}"

        topic_mode = RELAY_MODE_NAMES.get(mode, mode_name)
        msg.decoded = True
        msg.category = "relay"
        msg.topic = f"ltdc/DLG_RELAY/{relay_id}/{topic_mode}"
        msg.value = value

        # Feed air-in-pipe detector with mixer pump PWM (relay 3)
        if relay_id == 3 and mode == RelayMode.PWM:
            self._air_detector.update_pump_pwm(value)
        msg.details = {
            "relay_id": relay_id,
            "mode": mode_name,
            "value": value,
            "exfunc": exfunc,
        }

    def _decode_overview(self, msg: DecodedMessage, data: bytes):
        flags = data[0]
        ov_type = (flags >> 5) & 0x07
        idx = flags & 0x1F
        ov_mode = data[1]
        hours = struct.unpack_from("<H", data, 2)[0]
        heat_yield = struct.unpack_from("<I", data, 4)[0] if len(data) >= 8 else 0

        try:
            type_name = OverviewType(ov_type).name.lower()
        except ValueError:
            type_name = f"type_{ov_type}"

        topic_name = OVERVIEW_NAMES.get(ov_type, type_name)
        msg.decoded = True
        msg.category = "overview"
        msg.details = {
            "type": type_name,
            "index": idx,
            "mode": ov_mode,
            "hours": hours,
            "heat_yield_kwh": heat_yield,
        }

        # Only publish current period value (idx=0) to the legacy topic
        # Other indices are historical ring buffer entries
        if idx == 0:
            msg.topic = f"ltdc/DLG_OVERVIEW/{topic_name}"
            msg.value = heat_yield
        else:
            msg.topic = ""
            msg.value = None

    def _decode_statistic(self, msg: DecodedMessage, data: bytes):
        stat_id = data[0]
        value = struct.unpack_from("<h", data, 1)[0] if len(data) >= 3 else data[1]

        # Known statistic IDs
        stat_names = {
            0: "Leistung_VFS1",
            2: "Waermeleistung",   # Aktuelle thermische Leistung in Watt
        }
        name = stat_names.get(stat_id, str(stat_id))

        msg.decoded = True
        msg.category = "statistic"
        msg.topic = f"ltdc/DLG_STATISTIC/{name}"
        msg.value = value
        msg.details = {"stat_id": stat_id, "name": name, "value": value}

    def _decode_hcc(self, msg: DecodedMessage):
        func = msg.scbi_id.func
        data = msg.raw_data
        msg.category = "hcc"

        if func == HccFunc.HEATREQUEST and len(data) >= 2:
            raw_temp = data[0]
            heatsource = data[1]
            temp = BYTE2TEMP(raw_temp)
            msg.decoded = True
            msg.topic = "ltdc/HCC/heatrequest"
            msg.value = temp
            msg.details = {
                "temp_request": temp,
                "heatsource": "solar" if heatsource else "conventional",
                "raw_temp": raw_temp,
            }
        elif func == HccFunc.HC_STATE1 and len(data) >= 5:
            circuit = data[0]
            state = data[1]
            temp_flowset = BYTE2TEMP(data[2])
            temp_flow = BYTE2TEMP(data[3])
            temp_storage = BYTE2TEMP(data[4])
            msg.decoded = True
            msg.topic = f"ltdc/HCC/circuit{circuit}/state1"
            msg.value = temp_flow
            msg.details = {
                "circuit": circuit,
                "state": state,
                "temp_flow_set": temp_flowset,
                "temp_flow_actual": temp_flow,
                "temp_storage": temp_storage,
            }
        elif func == HccFunc.HC_STATE2 and len(data) >= 5:
            circuit = data[0]
            wheel = data[1]
            temp_set = BYTE2TEMP(data[2])
            temp_room = BYTE2TEMP(data[3])
            humidity = data[4]
            msg.decoded = True
            msg.topic = f"ltdc/HCC/circuit{circuit}/state2"
            msg.value = temp_room
            msg.details = {
                "circuit": circuit,
                "wheel": wheel,
                "temp_room_set": temp_set,
                "temp_room_actual": temp_room,
                "humidity": humidity,
            }
        elif func == HccFunc.HC_STATE3 and len(data) >= 5:
            circuit = data[0]
            op_mode = data[1]
            dewpoint = BYTE2TEMP(data[2])
            pump = data[3]
            on_reason = data[4]
            msg.decoded = True
            msg.topic = f"ltdc/HCC/circuit{circuit}/state3"
            msg.value = op_mode
            msg.details = {
                "circuit": circuit,
                "op_mode": op_mode,
                "dewpoint": dewpoint,
                "pump": pump,
                "on_reason": on_reason,
            }
        elif func == HccFunc.HC_STATE4 and len(data) >= 5:
            circuit = data[0]
            temp_min = BYTE2TEMP(struct.unpack_from("<H", data, 2)[0]) if len(data) >= 4 else 0
            temp_max = BYTE2TEMP(struct.unpack_from("<H", data, 4)[0]) if len(data) >= 6 else 0
            msg.decoded = True
            msg.topic = f"ltdc/HCC/circuit{circuit}/state4"
            msg.value = temp_max
            msg.details = {
                "circuit": circuit,
                "temp_min": temp_min,
                "temp_max": temp_max,
            }
        else:
            # Known HCC functions with short/unexpected data — mark decoded to suppress log spam
            msg.decoded = True
            msg.details = {"func": msg.scbi_id.func_name, "data_len": len(data), "data": data.hex()}

    def _decode_controller(self, msg: DecodedMessage):
        func = msg.scbi_id.func
        data = msg.raw_data
        msg.category = "controller"

        if func == CtrFunc.I_AM_HERE and len(data) >= 4:
            msg.decoded = True
            msg.topic = "ltdc/CTR/i_am_here"
            msg.details = {
                "can_id": data[0],
                "dev_id": data[1],
                "oem_id": data[2],
                "variant": data[3],
            }
        elif func == CtrFunc.HAS_ANYBODY and len(data) >= 1:
            msg.decoded = True
            msg.topic = "ltdc/CTR/has_anybody"
            msg.details = {"can_id": data[0]}
        elif func == CtrFunc.I_AM_RESET and len(data) >= 1:
            msg.decoded = True
            msg.topic = "ltdc/CTR/reset"
            msg.details = {"can_id": data[0]}
        else:
            msg.details = {"func": msg.scbi_id.func_name, "data": data.hex()}

    def _publish(self, msg: DecodedMessage):
        # Notify ESPHome callback
        if self.on_update and msg.topic and msg.value is not None:
            try:
                self.on_update(msg.category, msg.topic, msg.value, msg.details)
            except Exception:
                pass

    def _log_message(self, msg: DecodedMessage):
        if msg.decoded:
            log.debug("CAN [%s] %s/%s → %s = %s",
                      msg.scbi_id.msg_name, msg.scbi_id.prog_name,
                      msg.scbi_id.func_name, msg.topic, msg.value)
        else:
            # Only log truly new unknown messages once at INFO, then DEBUG
            sig = (msg.scbi_id.prog, msg.scbi_id.func)
            if sig not in self._seen_unknown:
                self._seen_unknown.add(sig)
                log.info("CAN new unknown: [%s] %s/%s raw=%s details=%s",
                         msg.scbi_id.msg_name, msg.scbi_id.prog_name,
                         msg.scbi_id.func_name, msg.raw_data.hex(), msg.details)
            else:
                log.debug("CAN unknown: [%s] %s/%s raw=%s",
                          msg.scbi_id.msg_name, msg.scbi_id.prog_name,
                          msg.scbi_id.func_name, msg.raw_data.hex())

    async def _check_anomalies(self, msg: DecodedMessage):
        alert = self._air_detector.check()
        if alert:
            log.warning("AIR IN PIPE detected: Warmwasser dropped %.0f°C→%.0f°C while pump PWM=%d",
                        alert["from_temp"], alert["to_temp"], alert["pump_pwm"])
            log.warning("Luft in Warmwasserleitung: Temp %.0f°C→%.0f°C (Δ%.0f°C) bei Pumpe PWM=%d",
                        alert['from_temp'], alert['to_temp'], alert['temp_drop'], alert['pump_pwm'])

    def get_unknown_messages(self) -> list[dict]:
        return [m.to_json() for m in self._unknown_messages]

    def get_stats(self) -> dict:
        return dict(self._stats)

    def get_sensor_values(self) -> dict[str, float]:
        return {self._sensor_names.get(k, str(k)): v for k, v in self._sensor_values.items()}
