# Shoulder joint firmware

<img src="media/joint-dial.gif" width="300" alt="Dial indicator repeatability test on the shoulder joint">

Repeatability test with a dial indicator: the joint comes back to within 0.22 mm.

<img src="media/joint-cad.jpg" width="420" alt="CAD model of the shoulder joint actuator">

Firmware for the cable-driven shoulder joint I built: an ESP32 drives the motor through a BTS7960 H-bridge, reads the joint angle from an AS5600 magnetic encoder, and runs closed-loop position control. It hosts its own Wi-Fi hotspot and a control page with manual, target-angle and sweep modes. More about the joint on [rhettbrewer.dev](https://rhettbrewer.dev).

Built with PlatformIO (`pio run -t upload`).

## Notes

The encoder has been completely changed to an **AS5600 over I²C**. The old
AS5048A is removed. This firmware does not use GPIO4, SPI, `pulseIn()`, or PWM
edge capture for angle feedback.

The ESP32 hosts a browser control page and drives the shoulder motor through a
BTS7960. Manual mode directly controls motor duty. Target Angle and Sweep use
validated AS5600 readings for closed-loop position control.

## Wiring

| ESP32 | Connect to |
|---|---|
| GPIO25 | BTS7960 RPWM |
| GPIO26 | BTS7960 LPWM |
| GPIO21 | AS5600 SDA |
| GPIO22 | AS5600 SCL |
| 5V/VIN | BTS7960 VCC, R_EN, and L_EN |
| 3V3 | AS5600 VCC |
| GND | BTS7960 GND and AS5600 GND; all grounds shared |

The AS5600 uses its fixed 7-bit I²C address `0x36`. The BTS7960 logic supply
and both enable pins were deliberately moved from 3.3 V to the ESP32 board's
USB-derived 5V/VIN pin. Its RPWM and LPWM inputs still receive normal 3.3 V
ESP32 signals; do not connect 5 V to GPIO25 or GPIO26.

Because the BTS7960 logic power comes from USB 5 V, its logic and enable pins
are powered only while the ESP32 is USB-tethered. Never connect the 12 V motor
battery to the ESP32 5V/VIN pin.

Not connected in this setup:

- Old AS5048A and GPIO4 encoder input
- Any SPI encoder pins or PWM capture signal
- BTS7960 R_IS/L_IS current-sense outputs
- Hardware e-stop

There is no hardware e-stop yet. Test unloaded at low duty and keep the
motor-power disconnect within reach.

## Build and flash

1. Connect the ESP32 using a data-capable USB cable.
2. Open this `firmware` folder in VS Code.
3. In PlatformIO, choose **Project Tasks > esp32dev > Build**.
4. Choose **Project Tasks > esp32dev > Upload**.
5. Open **Monitor** at 115200 baud.

Equivalent terminal commands are:

```sh
pio run
pio run --target upload
pio device monitor
```

The configured port is `/dev/cu.usbserial-0001`. If PlatformIO cannot find it,
run `ls /dev/cu.*` and update both `upload_port` and `monitor_port` in
`platformio.ini`. Some ESP32 boards require holding **BOOT** while upload
starts; release it once PlatformIO begins connecting or writing.

After flashing, connect to Wi-Fi `ShoulderJoint` using the password set in `AP_PASSWORD` (change it before flashing),
then open `http://192.168.4.1/`. If a cached copy of the old page appears,
reload the page.

## First test

1. Leave motor power disconnected and rotate the magnet/joint by hand.
2. Confirm Serial Monitor reports `AS5600: ok`, status `0x20`, and a smoothly
   changing raw count and angle.
3. Confirm the browser's encoder card shows raw count → angle → error → duty.
4. Reconnect motor power and use Manual Speed at a small value such as `20` or
   `-20` to confirm both motor directions.
5. Use Manual Speed to put the joint at the physical middle of its 180° travel,
   stop it, and press **Set Current Position as Middle (0°)**.
6. Try a small Target Angle move at low speed. If the initial motor polarity is
   wrong, the firmware stops for one loop, reverses its automatic mapping, and
   continues. It will stop with a fault if the corrected direction is also
   wrong.

## Middle/zero, Target Angle, and Sweep

There is one position calibration: the physical middle of the joint. Move the
joint there manually and press **Set Current Position as Middle (0°)**. Target
Angle and Sweep then use a fixed −90° to +90° workspace, giving 180° total
travel around that center. The middle setting resets when the ESP32 restarts,
and automatic movement is disabled until it is set again.

Manual Speed is deliberately open-loop. Negative values drive LPWM, positive
values drive RPWM, and neither the encoder reading nor the automatic ±90°
workspace blocks either direction. This makes it useful for positioning the
joint and testing the motor driver, but it also means the operator must stop
before reaching a physical limit.

Target Angle shows the actual joint angle as a green marker on the same track
as the draggable target thumb. The slider, exact-target number box, and Sweep
travel use 0.1° increments. Choose the target, select a maximum movement duty
from 1 to 255, and press Move. Far from the target the
controller uses proportional continuous drive. Inside the final 4° it waits for
fast motion to coast down, then uses short breakaway pulses instead of applying
the minimum useful duty continuously. It stops inside a 0.2° deadband and
corrects if the joint is pushed away. If the first motion increases the error,
it automatically learns the opposite motor polarity and continues; this
learned choice is reflected in the browser checkbox for the next move.

Sweep uses a fixed test-home angle rather than recording a new start after
every run. Set it with **Set Current Angle as Fixed Sweep Home**; if it has not
been set, the first run sets it automatically. Every later run first returns
to that exact home, settles, travels by the selected signed number of degrees,
pauses, and returns to the same saved home. This prevents small allowed return
errors from being added to the following run. The page reports the last signed
return error so repeatability can be measured directly. The repetition slider
runs 1 to 50 complete out-and-back cycles in one test, always using that same
fixed home; the browser reports the current and completed repetition counts.

Positive and negative travel values select opposite directions. Sweep speed is
a maximum PWM duty from 1 to 255, not calibrated degrees per second. The
turnaround measurement pause is adjustable from 0.0 to 60.0 seconds in 0.1
second increments. During that pause the motor command is zero and the browser
shows a countdown before the return leg. If the joint leaves the angle
deadband, the controller reacquires the turnaround target and restarts the
measurement pause.

The progress watchdog cancels automatic motion if the joint moves away from
the target or does not make progress. A brief AS5600 dropout immediately holds
motor duty at zero but leaves the move active so it can resume on the next good
sample. A fault lasting longer than 350 ms cancels Target Angle or Sweep. Manual
mode remains available for controlled wiring and motor-driver tests. The
browser watchdog also commands zero after two seconds without a client.

## AS5600 readings and diagnostics

The firmware reads the 12-bit `RAW ANGLE` register directly at 100 kHz. The
AS5600 uses special address-pointer behavior for this register, so `STATUS` is
read separately at a lower rate rather than crossing from status into angle in
one burst. A valid sample requires a successful angle transfer and a recently
confirmed magnet-detected flag. Too-weak and too-strong flags remain visible as
mounting warnings without making plausible data appear disconnected. The
AS5600 has 4096 positions per rotation, about 0.088° per raw count.

Serial diagnostics print this chain five times per second:

```text
raw -> raw angle -> filtered angle -> joint angle -> target -> error -> duty
```

Each read gets one short retry. The firmware deliberately does not repeatedly
tear down and recreate the ESP32 I²C driver after errors, because doing so can
turn an intermittent transfer into continuous reconnecting. The browser shows
status, read age, valid/rejected counts, retry totals, consecutive failures, and
the specific fault reason. A three-sample median and wrap-safe adaptive
low-pass filter reduce stationary decimal-place jitter while retaining quicker
response during real motion.

`ANGLE_KP` controls how strongly position error becomes duty outside the fine
zone. `POSITION_FINE_ZONE_DEG`, `POSITION_FINE_PULSE_ON_MS`, and
`POSITION_FINE_PULSE_PERIOD_MS` control the final creeping approach.
`ANGLE_DEADBAND_DEG` controls the no-chatter region around the target. Tune
conservatively only after motor direction, encoder direction, the middle/zero
point, and the magnet mounting have all been verified.
