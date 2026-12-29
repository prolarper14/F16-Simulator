# Joystick firmware

This program runs on the Arduino Uno. It measures how the stick is tilted and sends that to the PC 100 times per second. Everything else, such as dead zone and sensitivity, is set on the PC in `config/controls.toml`.

**Not yet tested on real hardware.** It compiles for the Uno, and its calculations and fault handling are tested on a PC with a simulated sensor (`tests/input/test_firmware.py`, which needs the g++ compiler). Your test below is the first real one.

## 1. Wiring

Unplug the USB cable before changing any wire.

| MPU9250 pin | Arduino Uno pin |
|---|---|
| SDA | A4 |
| SCL | A5 |
| GND | GND |
| VCC | 3.3V or 5V: **check your board first** |
| AD0 | GND (or not connected, on most boards) |

**Voltage warning.** The MPU9250 chip runs on 3.3 V. Many boards have a regulator and accept 5 V on VCC; others accept only 3.3 V and can be damaged by 5 V. Check the seller's page or the print on the board. The Uno also pulls SDA and SCL towards 5 V, so an I2C level shifter is the safe choice if your board has none.

This is the same wiring as your Flight Computer. The BMP180 and SD card are not needed; the BMP180 may stay connected.

## 2. Mounting

- The **X arrow** printed on the MPU9250 points **forward**, away from you.
- The **Z arrow** (the side with the chip) points **up**.
- Fix it firmly to the part of the stick that tilts. A loose board gives shaky readings.
- Leave the cable some slack, so tilting does not pull the wires out.

If one direction still comes out reversed, set `invert_pitch` or `invert_roll` to `true` in `config/controls.toml`. In the monitor this changes only the **command** columns; the **stick angle** columns always show the measured tilt.

## 3. Upload

1. Start the Arduino IDE. Choose **File > Open** and pick `joystick.ino` in this folder.
2. Plug in the Uno.
3. Choose **Tools > Board > Arduino AVR Boards > Arduino Uno**.
4. Choose **Tools > Port** and pick the port that appeared when you plugged it in.
5. Click **Upload** (the arrow) and wait for "Done uploading".
6. To look at the raw messages, open **Tools > Serial Monitor** and set it to **115200 baud**. You should see something like this:

   ```
   INFO,F-22 joystick starting
   INFO,Calibrating: keep the stick still
   JOY,1,0,2870,0.42,-1.10,87.31,0*44
   ```

   Your numbers will differ.
7. **Close the Serial Monitor.** Only one program can use the port.

## 4. Test checklist

In a terminal, in the project folder, run:

```
uv run python tools/stick_monitor.py
```

Connecting restarts the Uno, so hold the stick still, in its middle position, until the status says `ok` (about 3 seconds). Press Ctrl+C to stop.

- [ ] "Connected to" shows the Uno's port, and the status goes from `calibrating` to `ok`.
- [ ] Tilting the stick **right** shows **positive roll**.
- [ ] Pulling the stick **back** shows **positive pitch**.
- [ ] With the stick still for 30 seconds, roll and pitch stay within about 1 degree.
- [ ] `msg/s` is at least 50. The aim is 100.
- [ ] `rejected` hardly rises. One or two at the start are normal.
- [ ] Unplug the USB cable: the status becomes `not connected`. Plug it in again: after calibrating it returns to `ok`.

Please report any item that fails, with a copy of the monitor's output.

To see what the monitor should look like without hardware, add `--fake` to the command.

## 5. If something goes wrong

| What you see | What to do |
|---|---|
| `not connected`, "No Arduino found" | Check the cable; some USB cables only charge. If the Arduino IDE does show a port, try `--port COM3` with its number. If that works, write it as `port` in `config/controls.toml`. |
| `not connected`, "Access is denied" | Another program has the port. Close the Serial Monitor and the simulator. |
| `fault`, "MPU9250 not found", "stopped answering" or "lost power" | Check the four wires and AD0, then press the Uno's reset button. These faults never clear by themselves. |
| `calibrating` never ends, and "keep the stick still" stays | The stick is moving. Rest it on something firm. |
| `calibrating` never ends, and `rejected` keeps rising | The Uno has another program on it, or the baud rate differs. Upload this one again. If "Connected to" shows a port that is not the Uno's, add `--port COM3` with the right number. |
| `calibrating` never ends, and nothing else happens | The monitor is probably listening to another USB device. Compare the port after "Connected to" with the one in the Arduino IDE, and add `--port COM3` with the right number. |
| `fault` now and then | A loose wire, most likely SDA, SCL or VCC. |

## 6. Compass (optional)

Roll and pitch do not need the compass, and a missing one is not an error. It matters only if you set `use_imu_yaw = true`, which is off by default because metal and motors indoors disturb it.

To calibrate it, open the Serial Monitor and send `m`. Turn the stick slowly in every direction for 30 seconds, copy the last three numbers into `COMPASS_OFFSET` in `joystick.ino`, and upload again.
