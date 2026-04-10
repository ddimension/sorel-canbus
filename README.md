# sorel-canbus

Python decoder for the SOREL SCBI CAN bus protocol used by MTDCv5 and similar solar thermal controllers.

## Features

- Full SCBI protocol decoder (sensors, relays, statistics, overview, HCC, controller)
- Async listener with USB hotplug resilience
- python-can slcan interface (USBtin, no kernel module needed)
- Air-in-pipe detection via temperature anomaly monitoring
- Energy ring buffer decoding (days, weeks, months, years, total)

## Installation

```bash
pip install sorel-canbus
```

## Quick Start

```python
import asyncio
from sorel_canbus import SorelCanBus

async def main():
    bus = SorelCanBus(
        serial_port="/dev/serial/by-id/usb-USBtin_...",
        on_update=lambda cat, topic, val, det: print(f"{topic} = {val}"),
    )
    await bus.start()

asyncio.run(main())
```

## SCBI Protocol

The SOREL CAN Bus Interface (SCBI) uses 29-bit extended CAN IDs encoding:
- Program ID (DATALOGGER, HCC, CONTROLLER, ...)
- Client ID
- Function (SENSOR, RELAY, STATISTIC, OVERVIEW, ...)
- Protocol version and message type

### Decoded Message Types

| Category | Description |
|----------|-------------|
| sensor | Temperature, flow, pressure sensors (S0-S7) |
| relay | Relay states: switched (on/off), PWM (0-254) |
| statistic | Thermal power (VFS), heat yield |
| overview | Energy ring buffer (day/week/month/year/total) |
| hcc | Heating circuit controller states |
| controller | Bus discovery, reset notifications |

## License

MIT
