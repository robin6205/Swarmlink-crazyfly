# CF14 front-flip test

## Stock firmware trial

Run `.venv/bin/python cf14_wasd.py --stock-flip` to try `p` with the stock PID controller over Crazyradio. Use a launch pad level with or above the net and leave space above and along the flip path. Takeoff is automatic. Use WASD to position CF14 over the net. Tap `p` to climb if below 0.98 m above the launch pad. A steady hover above that minimum can start the flip at its current height. Allow room for up to 0.45 m of upward travel above the starting hover. The controller checks the hover, then estimates thrust response during an upright climb before starting the rotation. `k` cuts the motors, and `l` cancels before rotation or requests landing after recovery.

If CF14 sways in normal hover, compare a run with `--position-only`. It uses the initial Vicon pose to establish heading and sends only XYZ in flight. Wait for a steady hover before attempting a flip.

The stock trial uses the Vicon launch height and runtime firmware parameters. Power cycling clears those runtime changes if the radio disconnects before the script restores them. The stock trial has been exercised in simulation. Live behavior depends on CF14's stock rate loop, motor response, and radio timing.

## CF14 and CF2 formation

Place CF14 in the middle and CF2 at 12 o’clock as viewed from the pilot's position. Point both noses toward 3 o’clock. Launch placement and heading are read from Vicon. CF2 uses body `cf2` and radio address `radio://0/80/2M/E7E7E7E709`. It follows CF14’s measured position at the same altitude with the recorded side offset.

```bash
.venv/bin/python cf14_wasd.py --cf2 --stock-flip
```

Use `--cf2` by itself to check formation hover. In the paired flip mode, `p` raises the pair if either is below the minimum and widens the formation to 1.00 m if needed. Position both aircraft over the net and leave clearance along both flip paths. When both have settled, tap `p` again. Both aircraft must pass the hover and upright thrust checks. The measured side separation must be at least 0.85 m before the pair flip. One command loop sends both trajectories and cuts both motors if the separation drops below 0.50 m or critical tracking fails during the maneuver. These are software limits, and the paired flip still needs live validation.

## Onboard flip

The `p` key requests one front flip when `cf14_wasd.py` runs with `--flip`. The onboard controller accepts the request from a steady, level hover over the net and returns to the previous hover target. `l` and Ctrl+C request a landing after recovery. `k` sends the emergency motor stop, including during the flip. An emergency stop cuts thrust and requires a reboot.

## Firmware

Use the Bitcraze `2026.08` source with its submodules and an Arm embedded GCC toolchain. Build for CF14's actual platform and propeller configuration. The commands below select the `cf2` platform, whose default configuration uses the Crazyflie 2.1+ propeller calibration. For a legacy-propeller Crazyflie 2.1, select **Legacy Propellers** under the Crazyflie 2.X platform setup in `menuconfig` before the final build. Confirm the hardware before flashing. [Bitcraze build and flash guide](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/building-and-flashing/build/)

```bash
git clone --branch 2026.08 --recurse-submodules https://github.com/bitcraze/crazyflie-firmware.git ../crazyflie-firmware
make -C firmware/cf14_flip CRAZYFLIE_BASE="$PWD/../crazyflie-firmware" cf2_defconfig
make -C firmware/cf14_flip CRAZYFLIE_BASE="$PWD/../crazyflie-firmware" menuconfig
make -C firmware/cf14_flip CRAZYFLIE_BASE="$PWD/../crazyflie-firmware" -j4
```

The prepared images are `firmware/cf14_flip/build/cf2.bin` for 2.1+ propellers and `firmware/cf14_flip/build/cf2-legacy-propellers.bin` for legacy propellers. A local rebuild writes `cf2.bin` with the selected configuration. Reflash if CF14 is running the earlier flip firmware that took a horizontal radius. With the props removed and CF14 on the bench, flash the matching build and check that its app responds. The example uses the 2.1+ image.

```bash
.venv/bin/cfloader flash firmware/cf14_flip/build/cf2.bin stm32-fw -w radio://0/80/2M/E7E7E7E714
.venv/bin/python cf14_wasd.py --check-flip
```

## Flight

Measure CF14's all-up mass in grams and the net and ceiling in absolute Vicon Z meters. The onboard controller checks for at least 0.50 m above and below the hover point. The pilot is responsible for horizontal clearance over the net.

Set `MASS_G`, `NET_Z`, and `CEILING_Z` to the measured values, then run from the repo terminal. The script automatically takes off after it verifies the app and passes Vicon preflight.

```bash
.venv/bin/python cf14_wasd.py --flip "$MASS_G" "$NET_Z" "$CEILING_Z"
```

Move to the test location and a steady hover, then tap `p` once. The controller stops the motors if the airframe crosses the supplied altitude bounds, the tracking keepalive expires, or the maneuver fails to recover in time. The stock Crazyflie supervisor remains active throughout. [Bitcraze crash handling](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/crash_handling/)
