# FPLC_controller

Raspberry Pi hardware controller for a Pharmacia-era FPLC (Fast Protein Liquid Chromatography) system. This is the half of a two-Pi control system that sits **inside the cold room**, wired directly to the instrument electronics, and drives:

- 2x Pharmacia **P-500** pumps (Pump A, Pump B — isocratic or binary gradient)
- 1x Pharmacia/LKB **FRAC-200** fraction collector
- 1x UV monitor — **Pharmacia UV-MII** or **Uvcord SII**
- 1x **MV-7** motorized injection/wash valve

It has no display of its own. It's driven remotely, over a private network link, by its companion GUI application in [`FPLC_GUI`](https://github.com/sybednar/FPLC_GUI), which runs on a second Pi outside the cold room.

> This project began as a personal lab-automation build and is being open-sourced for the wider research community. The code reflects an ongoing learning process — see [Known limitations](#known-limitations--roadmap) below for what's on the list to harden, and contributions are welcome.

## How the two-Pi system fits together

```
   COLD ROOM                                    BENCH (outside cold room)
┌───────────────────────┐   direct Ethernet    ┌─────────────────────────┐
│   Controller Pi        │◄─────────────────────►│   GUI Pi                 │
│   (this repo)           │  192.168.10.2 ↔ .1    │   (FPLC_GUI repo)        │
│                          │  TCP :5000            │                          │
│  drives pumps, valve,   │                       │  touchscreen, method     │
│  fraction collector,    │                       │  editor, live plot,      │
│  UV monitor ADC          │                       │  data logging            │
└───────────────────────┘                       └─────────────────────────┘
```

This Pi is the **TCP client**: it dials out to the GUI Pi's IP address on a dedicated point-to-point Ethernet link and stays connected for the life of the run, sending sensor data and status messages and receiving method commands. See [`FPLC_GUI`](https://github.com/sybednar/FPLC_GUI) for the other half of the system, and the manual for full operating instructions.

## Hardware this drives

| Component | Interface | Notes |
|---|---|---|
| Pump A / Pump B (P-500) | MCP23017 I/O expander (I2C, address `0x21`) + GPIO13/GPIO12 (step pulses) | Run/standby, internal/external speed control, and wash-start lines per pump |
| Fraction collector (FRAC-200) | GPIO 5, 6, 16, 22, 26 | Start/stop, pause/resume, operable-in/out, error |
| UV monitor (UV-MII / Uvcord SII) | Adafruit ADS1115 16-bit ADC (I2C) | Two channels sampled at a configurable rate; full-scale voltage differs by monitor type |
| MV-7 valve | GPIO 27 (direction), GPIO 17 (motor), GPIO 4 (position sensor) + MCP23017 port B (position readback) | Rotates between LOAD / INJECT / WASH |
| Status LEDs | GPIO 19 (green — connected), GPIO 20 (boot indicator, device-tree overlay), GPIO 21 (link-lost) | See [Status LEDs](#status-leds) |

Wiring diagrams and the interface board schematic are maintained separately from this repo — reach out to the maintainer for build documentation.

## Requirements

- Raspberry Pi 5, Raspberry Pi OS (Bookworm or newer — this code uses the `gpiod` v2.x character-device GPIO API, not the older `RPi.GPIO`, since `RPi.GPIO` does not work on the Pi 5's GPIO architecture)
- I2C enabled (`sudo raspi-config` → Interface Options → I2C)
- Python 3.11+
- Python packages: `gpiod`, `smbus2`, `Adafruit-ADS1x15`

```bash
python3 -m venv ~/FPLC_client
source ~/FPLC_client/bin/activate
pip install gpiod smbus2 Adafruit-ADS1x15
```

## Repository contents

| File | Purpose |
|---|---|
| `FPLC_client.py` | Main entry point — GPIO setup, TCP client, pump/fraction-collector/UV-ADC/error-detection control loops, heartbeat |
| `mv7_valve_controller.py` | `MV7ValveController` class used by `FPLC_client.py` to drive the MV-7 valve |
| `MV-7_Valve_manual_0.4.py` | Standalone interactive test script for exercising the MV-7 valve by hand, independent of the full client |
| `older versions_test/GPIOD_LED and button_test.py` | Minimal `gpiod` blink/button example used during bring-up |
| `git_client_update.sh` | Convenience script for committing and tagging releases of this file |

## Configuration

Network and filesystem paths are currently set as constants near the top of `FPLC_client.py` rather than a separate config file (see [Known limitations](#known-limitations--roadmap)) — check these match your setup before running:

| Setting | Current value | Where |
|---|---|---|
| GUI Pi address (private link) | `192.168.10.1` | `server_ip` in `FPLC_client.py` |
| Pairing port | `5000` | `server_port` in `FPLC_client.py` |
| This Pi's private-link address | `192.168.10.2` | set at the OS network level, eth0 |
| GPIO chip | `gpiochip0` | `FPLC_client.py` |
| MCP23017 I2C address | `0x21` | `FPLC_client.py` |

### Network wiring

This Pi has two physically independent network paths, and it's worth keeping them straight when troubleshooting:

1. **Pairing link:** the onboard RJ45 port is cabled *directly* to the GUI Pi's onboard RJ45 port — no switch in between. This is the private `192.168.10.x` link above, and it carries only the pairing/control traffic between the two Pis.
2. **Institutional network access:** a separate USB 3.0-to-Ethernet adapter connects this Pi to a network switch, which uplinks to the building's wired network — used for remote access (e.g. Raspberry Pi Connect), SSH, and updates. Each Pi has its own adapter; both adapters share the same switch. This path plays no part in pairing — a problem here won't stop the FPLC system from working, and vice versa.

## Status LEDs

| LED | GPIO | Meaning |
|---|---|---|
| Green | 19 | Lit once the TCP connection to the GUI Pi is established; goes out immediately if a heartbeat send fails |
| Blue | 20 | Device-tree "boot indicator" (`dtoverlay=gpio-led,gpio=20,trigger=default-on`) — lights automatically at power-on, independent of this script. Indicates the Pi has booted, **not** that it's paired |
| Red | 21 | Lights only if a previously-good connection is subsequently lost |

Add the blue boot-indicator overlay by appending to `/boot/firmware/config.txt`:
```
# Custom boot indicator LED on GPIO20
dtoverlay=gpio-led,gpio=20,trigger=default-on,label=boot_indicator
```

## Running as a service

`FPLC_client.py` is designed to run unattended and reconnect automatically, so it's installed as a systemd service:

```ini
# /etc/systemd/system/fplc_client.service
[Unit]
Description=FPLC Client Service
After=network.target

[Service]
Type=simple
User=root
WorkingDirectory=/home/sybednar/FPLC_client/FPLC_interface
ExecStart=/home/sybednar/FPLC_client/bin/python /home/sybednar/FPLC_client/FPLC_interface/FPLC_client.py
Restart=on-failure
# Recommended addition — see "Known limitations" below:
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now fplc_client.service
sudo systemctl status fplc_client.service
sudo journalctl -u fplc_client.service -f
```

The client retries its connection to the GUI Pi every 2 seconds until it succeeds, so it's safe to start this service before the GUI is running.

## Known limitations / roadmap

This is early-stage, personally-developed lab automation code, being cleaned up for community use. A detailed engineering review with specific fixes is maintained separately; the headline items:

- Server IP/port and filesystem paths are hardcoded rather than read from a config file.
- Python's stdout is buffered under systemd by default — add `Environment=PYTHONUNBUFFERED=1` (included above) so `journalctl` shows output in real time.
- No automatic pause of the pumps if network connectivity is lost mid-run — currently a hard requirement for anyone deploying this on a system where an interrupted run has safety or sample-loss consequences.
- No unit tests yet for the hardware-independent logic (valve direction/step calculation, message parsing).

## License

Not yet specified in this repository — add a `LICENSE` file (MIT or BSD-3-Clause are common choices for lab-hardware projects like this) before treating this as open source.

## Related

- [`FPLC_GUI`](https://github.com/sybednar/FPLC_GUI) — the touchscreen control application this Pi pairs with
