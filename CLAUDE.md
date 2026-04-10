# sorel-canbus

Python SCBI CAN bus protocol decoder for SOREL MTDCv5 and similar solar thermal controllers.

## Architecture

```
sorel_canbus/
└── __init__.py    — SorelCanBus, ScbiId, Enums, AirInPipeDetector, DecodedMessage
tests/
└── test_canbus.py — 23 tests
```

## SCBI Protocol

SOREL CAN Bus Interface (SCBI) — 29-bit extended CAN IDs:

```
CAN ID (4 bytes little-endian):
  Byte 0: prog    (ScbiProg: DATALOGGER=0x80, HCC=0x85, CONTROLLER=0x0B)
  Byte 1: client
  Byte 2: func    (DlgFunc: SENSOR=1, RELAY=2, STATISTIC=6, OVERVIEW=7)
  Byte 3: prot[2:0] + msg[4:3] (ScbiMsg: REQUEST=0, RESPONSE=2, ERROR=3)
```

### Decoded Message Types

| Func | Payload | Decoding |
|------|---------|----------|
| SENSOR | `[id][value_le16][type][subtype]` | Temperature (÷10), flow, pressure |
| RELAY | `[id][mode][value][exfunc...]` | switched (0/255), PWM (0-254) |
| STATISTIC | `[id][value_le16]` | Thermal power (W), VFS power |
| OVERVIEW | `[flags][mode][hours_le16][kwh_le32]` | Energy ring buffer (day/week/month/year/total) |
| HCC | (varies) | Heating circuit setpoints, states, heat demand |

### Sensor Overflow
`value ≈ 3276` (0x7FEC/10) = sensor not connected.

## Classes

### SorelCanBus (async)
- python-can slcan interface (USBtin, no kernel module)
- USB hotplug resilience with reconnect
- `on_update(category, topic, value, details)` callback
- Topics: `ltdc/DLG_SENSOR/{name}`, `ltdc/DLG_RELAY/{id}/{mode}`, etc.
- Deduplicates unknown messages (first INFO, then DEBUG)

### AirInPipeDetector
Detects air in hot water pipes: temperature drop >10°C within 5s while pump is running.
- `update_warmwater(ts, temp)` — fed by sensor ID 6
- `update_pump_pwm(value)` — fed by relay 3 (mixer pump)
- `check()` → `Optional[dict]` with `temp_drop`, `from_temp`, `to_temp`, `pump_pwm`
- 120s cooldown to prevent spam

### Known Sensor IDs (SOREL MTDCv5)
| ID | Name | Type |
|----|------|------|
| 0 | Cold water (S1) | Temperature |
| 1 | Circulation (S2) | Temperature |
| 6 | Hot water (S7) | Temperature |
| 7 | Flow VFS (S8) | Flow |

## Dependencies
- `python-can>=4.0`
- `pyserial>=3.5`

Pure Python, no cross-compilation needed.

## Tests
```bash
python3 -m pytest tests/ -v  # 23 tests
```
