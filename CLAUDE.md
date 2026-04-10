# sorel-canbus

Python SCBI CAN-Bus Protokoll-Decoder für SOREL MTDCv5 und ähnliche Solarregler.

## Architektur

```
sorel_canbus/
└── __init__.py    — SorelCanBus, ScbiId, Enums, AirInPipeDetector, DecodedMessage
tests/
└── test_canbus.py — 23 Tests
```

## SCBI Protokoll

SOREL CAN Bus Interface (SCBI) — 29-Bit Extended CAN IDs:

```
CAN ID (4 Bytes little-endian):
  Byte 0: prog    (ScbiProg: DATALOGGER=0x80, HCC=0x85, CONTROLLER=0x0B)
  Byte 1: client
  Byte 2: func    (DlgFunc: SENSOR=1, RELAY=2, STATISTIC=6, OVERVIEW=7)
  Byte 3: prot[2:0] + msg[4:3] (ScbiMsg: REQUEST=0, RESPONSE=2, ERROR=3)
```

### Dekodierte Nachrichtentypen

| Func | Payload | Dekodierung |
|------|---------|-------------|
| SENSOR | `[id][value_le16][type][subtype]` | Temperatur (÷10), Durchfluss, Druck |
| RELAY | `[id][mode][value][exfunc...]` | switched (0/255), PWM (0-254) |
| STATISTIC | `[id][value_le16]` | Wärmeleistung (W), VFS-Leistung |
| OVERVIEW | `[flags][mode][hours_le16][kwh_le32]` | Energie-Ringpuffer (Tag/Woche/Monat/Jahr/Gesamt) |
| HCC | (variiert) | Heizkreis-Sollwerte, Zustände, Wärmeanforderung |

### Sensor-Overflow
`value ≈ 3276` (0x7FEC/10) = Sensor nicht angeschlossen.

## Klassen

### SorelCanBus (async)
- python-can slcan Interface (USBtin, kein Kernel-Modul)
- USB-Hotplug-Resilienz mit Reconnect
- `on_update(category, topic, value, details)` Callback
- Topics: `ltdc/DLG_SENSOR/{name}`, `ltdc/DLG_RELAY/{id}/{mode}`, etc.
- Dedupliziert unbekannte Nachrichten (erst INFO, dann DEBUG)

### AirInPipeDetector
Erkennt Luft in Warmwasserleitungen: Temperatureinbruch >10°C in 5s bei laufender Pumpe.
- `update_warmwater(ts, temp)` — gefüttert von Sensor ID 6
- `update_pump_pwm(value)` — gefüttert von Relay 3 (Mischerpumpe)
- `check()` → `Optional[dict]` mit `temp_drop`, `from_temp`, `to_temp`, `pump_pwm`
- 120s Cooldown gegen Spam

### Bekannte Sensor-IDs (SOREL MTDCv5)
| ID | Name | Typ |
|----|------|-----|
| 0 | Kaltwasser (S1) | Temperatur |
| 1 | Zirkulation (S2) | Temperatur |
| 6 | Warmwasser (S7) | Temperatur |
| 7 | Durchfluss VFS (S8) | Flow |

## Dependencies
- `python-can>=4.0`
- `pyserial>=3.5`

Reines Python, kein Cross-Compile.

## Tests
```bash
python3 -m pytest tests/ -v  # 23 Tests
```
