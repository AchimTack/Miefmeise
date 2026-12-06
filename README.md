# Miefmeise

**An analog CO2 indicator: a little 3D-printed bird that keels over when the air gets stuffy.**

*Mief* is German for stale, stuffy air, and a *Meise* is a tit (the bird). Like the canary in the
coal mine, Miefmeise sits upright while the air is fine. When CO2 rises above 1000 ppm, it tips over,
which means it's time to open a window. It stands up again once the level drops back below 900 ppm.

![Enclosure preview](docs/preview.png)

- **Sensor:** Sensirion SCD30 (NDIR CO2 plus temperature and humidity).
- **Controller:** Raspberry Pi Pico W or ESP32 DevKit V1.
- **Actuator:** MG90S micro servo. The bird is clipped onto the servo horn.
- **Standalone:** The logic runs on the microcontroller. Wi-Fi and Home Assistant are optional.
- **Mounting:** A keyhole for a wall screw, or the IKEA SKÅDIS pegboard via a dovetail adapter.

## Variants

| Board | Board position | USB | Firmware options |
|---|---|---|---|
| Raspberry Pi Pico W | in the lid, centred | Micro-USB, bottom centre | MicroPython (easiest) or ESPHome |
| ESP32 DevKit V1 (30 pin) | on the front plate, right of the servo | bottom right | ESPHome |

Every variant comes with two lids: one with a keyhole for a wall screw, and one with a dovetail
groove for the SKÅDIS adapter.

## Repository layout

```
cad/
  miefmeise.py        parametric generator for all parts (Python, numpy)
  sdf.py              tiny signed-distance-field toolkit used by the generator
stl/
  common/             bird, SKÅDIS adapter
  pico-w/             shell, lid, lid-skadis for the Pico W
  esp32/              shell, lid, lid-skadis for the ESP32
firmware/
  pico-w-micropython/ main.py – standalone, no toolchain needed
  pico-w-esphome/     ESPHome config for the Pico W
  esp32-esphome/      ESPHome config for the ESP32 (+ a Home-Assistant-driven variant without sensor)
  secrets.yaml.example
docs/preview.png
```

## Bill of materials

| Qty | Part | Note |
|---|---|---|
| 1 | Raspberry Pi Pico W **or** ESP32 DevKit V1 (30 pin) | with soldered pin headers |
| 1 | Sensirion SCD30 | |
| 1 | MG90S servo | with the single-arm horn and its screws |
| 6 | M2 × 5 mm self-tapping screws, pan head | 4 for the board, 2 for the SCD30 |
| 7 | Dupont jumper wires (female–female) | |
| 1 | USB cable + 5 V power supply | Micro-USB (Pico W) or matching the ESP32 board |
| – | optional: IKEA SKÅDIS pegboard | for the SKÅDIS lid + adapter |

## Printing

All STLs are already oriented for printing. They should print without supports.

| Part | Orientation |
|---|---|
| Shell | front face on the bed |
| Lid | outer face on the bed |
| Bird | front face on the bed |
| SKÅDIS adapter | on its side, so the hook profile lies in every layer |

Recommended settings: PLA or PETG, 0.2 mm layer height, **4 perimeters**. With 4 perimeters the
small screw posts print solid and don't split when you drive the self-tapping screws in.

## Wiring

### Raspberry Pi Pico W

| From | To Pico W |
|---|---|
| SCD30 VIN | 3V3(OUT), pin 36 |
| SCD30 GND | GND, pin 38 |
| SCD30 SDA | GP4, pin 6 |
| SCD30 SCL | GP5, pin 7 |
| SCD30 SEL | leave unconnected (selects I2C) |
| Servo red | VBUS, pin 40 (5 V from USB) |
| Servo brown | GND |
| Servo orange (signal) | GP15, pin 20 |

### ESP32 DevKit V1

| From | To ESP32 |
|---|---|
| SCD30 VIN / GND | 3V3 / GND |
| SCD30 SDA / SCL | GPIO21 / GPIO22 |
| SCD30 SEL | leave unconnected |
| Servo red / brown | VIN (5 V) / GND |
| Servo orange (signal) | GPIO13 |

Power the SCD30 from **3.3 V**. That keeps its I2C lines at 3.3 V, which is safe for both boards.
If the sensor doesn't respond, add 4.7 kΩ pull-up resistors from SDA and SCL to 3V3.

## Assembly

1. **Servo:** Push it into the front plate from the inside, with the gear tower through the round
   hole, and fix it with the two screws that came with the servo.
2. **Sensor:** Screw the SCD30 onto its posts with two M2 × 5 screws. The component side faces the
   front and the pin header faces back. Don't press on the optical cell.
3. **Board:**
   - *Pico W:* Screw it into the lid with the component side towards the lid and the USB socket
     pointing down.
   - *ESP32:* Screw it onto the standoffs on the front plate.
4. **Wiring:** Connect everything as described in [Wiring](#wiring).
5. **Lid:** Snap the lid in. To open it again, use the notch at the bottom. *Pico W:* unplug the USB
   cable before you take the lid off, otherwise the plug holds the lid in place.
6. **Bird:** Press the servo horn into the pocket on the back of the bird, put the bird on the servo
   shaft and fix it with the horn screw through the hole in the bird.

## Firmware

### Option A – Pico W with MicroPython (easiest)

Everything runs from the terminal on macOS, Linux and Windows. These steps use
[mpremote](https://docs.micropython.org/en/latest/reference/mpremote.html).

```bash
# 1. Flash MicroPython: download the latest RPI_PICO_W .uf2 from
#    https://micropython.org/download/RPI_PICO_W/
#    Hold BOOTSEL while plugging in USB, then copy the .uf2 onto the RPI-RP2 drive
#    (on macOS use: cp -X RPI_PICO_W-*.uf2 /Volumes/RPI-RP2/)

# 2. Install mpremote
python3 -m venv ~/.venvs/mpremote
~/.venvs/mpremote/bin/pip install mpremote

# 3. Try it out, then install it permanently
cd firmware/pico-w-micropython
~/.venvs/mpremote/bin/mpremote run main.py
~/.venvs/mpremote/bin/mpremote cp main.py :main.py
~/.venvs/mpremote/bin/mpremote reset
```

You change the threshold, the hysteresis and the servo positions (`POS_UP`, `POS_DOWN`) at the top
of `main.py`. While the bird is down, the onboard LED is lit.

### Option B – Pico W with ESPHome

Use `firmware/pico-w-esphome/miefmeise-pico-w.yaml`:

1. Copy `firmware/secrets.yaml.example` to `secrets.yaml` and fill it in.
2. In the ESPHome Device Builder, choose *Install → Manual download → UF2*.
3. Hold BOOTSEL while plugging in USB and copy the `.uf2` onto the RPI-RP2 drive.

Later updates go over the air (OTA).

### Option C – ESP32 with ESPHome

`firmware/esp32-esphome/miefmeise-esp32.yaml` has the same features as option B. You can flash it
directly via USB from the ESPHome Device Builder.

With options B and C, Home Assistant also gets the CO2, temperature and humidity readings, plus a
*Test tip over* button. The threshold, the hysteresis and the up/down positions are adjustable and
stored on the device. Without Home Assistant or Wi-Fi the device keeps working, and it doesn't reboot.

### Option D – ESP32 without its own sensor (Home Assistant drives it)

`firmware/esp32-esphome/miefmeise-esp32-ha-remote.yaml` together with
`ha-automation-example.yaml` moves the bird based on any CO2 sensor you already have in
Home Assistant. You can then leave the SCD30 out.

### Calibrating the servo positions

The bird's upright and tipped angles depend on how you put the horn on the servo shaft. Adjust
*Position up* and *Position down* (range −100 … +100) until the bird stands straight and lies
nicely tipped. If it tips the wrong way, swap the two values.

The SCD30's automatic self-calibration assumes that the room gets fresh air (≈ 400 ppm) regularly.

## Regenerating the STL files

Everything is defined in `cad/miefmeise.py`: dimensions, clearances, component positions, vent
pattern and roof pitch.

```bash
pip install numpy scikit-image matplotlib
cd cad
python3 miefmeise.py --preview              # all variants -> ../stl, preview -> ../docs/preview.png
python3 miefmeise.py --board pico-w         # one variant only
python3 miefmeise.py --res 0.2 --res-bird 0.1   # finer mesh (slower, bigger files)
```

Useful parameters:

| Parameter | What it sets |
|---|---|
| `DEPTH` | enclosure depth |
| `PILOT_R` | pilot hole radius for the screws |
| `C_HOLES` | SCD30 mounting hole positions |
| `P_*` / `E_*` | board positions and USB openings |
| `H_*` | servo horn pocket in the bird |

## Related projects

- [co2narienvogel](https://github.com/netzbasteln/co2narienvogel) by netzbasteln – another take on
  the CO2 canary idea.
