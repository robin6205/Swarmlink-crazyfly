# CF14 front-flip test

## Stock firmware trial

Run `.venv/bin/python cf14_wasd.py --stock-flip` to try `p` with the stock PID controller over Crazyradio. Use a launch pad level with or above the net and leave space above and along the flip path. Takeoff is automatic. Use WASD to position CF14 over the net. Tap `p` to climb if below 0.98 m above the launch pad. A steady hover above that minimum can start the flip at its current height. Allow room for up to 0.45 m of upward travel above the starting hover. The controller checks the hover, then estimates thrust response during an upright climb before starting the rotation. `k` cuts the motors, and `l` cancels before rotation or requests landing after recovery.

If CF14 sways in normal hover, compare a run with `--position-only`. It uses the initial Vicon pose to establish heading and sends only XYZ in flight. Wait for a steady hover before attempting a flip.

After the turn, each aircraft switches back to onboard position control once it is upright and its rotation has slowed. It returns to its measured Vicon position from just before the flip and hovers there. If an aircraft cannot regain an upright attitude with a low rotation rate, the script stops its motors and lands the aircraft that recovered.

The stock trial uses the Vicon launch height and runtime firmware parameters. Power cycling clears those runtime changes if the radio disconnects before the script restores them. The stock trial has been exercised in simulation. Live behavior depends on CF14's stock rate loop, motor response, and radio timing.

## CF14, CF2, and CF13 formation

Place CF14 in the middle pointing toward 3 o’clock, with CF2 at 12 o’clock and CF13 at 6 o’clock as viewed from the pilot's position. Vicon measures the pad positions and headings. CF2 uses body `cf2` at `radio://0/80/2M/E7E7E7E709`. CF13 uses body `cf13` at `radio://0/80/2M/E7E7E7E713`. All three climb over their own pads while the followers turn to match CF14’s launch heading. WASD becomes available once all selected aircraft settle over their pads within 12° of that heading. The followers move with CF14 at their recorded offsets. Pressing `h` restores the launch offsets.

```bash
.venv/bin/python cf14_wasd.py --cf2 --cf13 --stock-flip
```

Omit `--stock-flip` to fly the formation without the flip control. Either follower flag can also be used on its own. In flip mode, `p` can raise the formation if any aircraft is below the minimum. If a follower is too close to CF14, it moves outward to a 0.60 m side offset. During widening one follower moves at a time while the other aircraft hold. If a drone strays more than 0.12 m from its path or hold point, or fails to reach its waypoint, the script lands the formation. With both followers at the 0.60 m target, the formation spans 1.20 m between their centers and needs room for all three flip paths. If widening runs, wait for the spacing-ready message and a steady hover before tapping `p` again. Each aircraft must pass the hover and upright thrust checks. Every pair needs at least 0.58 m of measured side separation and heading agreement within 8°. Each estimator's heading must also be within 8° of Vicon.

In XYZ-only mode, the takeoff and flip checks can correct abrupt Vicon heading jumps when the corrected heading agrees with the current onboard estimate within 8°. The correction preserves heading changes as followers align during takeoff.

One command loop sends all flip trajectories and checks every pair using a shared Vicon frame. The Vicon stream rejects sudden position jumps before forwarding poses to the aircraft. While any aircraft is still under flip control, the script can use fresh onboard velocity to extrapolate from each aircraft's last accepted pose for up to 0.25 s while Vicon frames keep arriving. A stalled frame stream, stale onboard telemetry, or a longer pose gap triggers the emergency stop in this phase.

Once all aircraft have handed back to onboard position control, a Vicon gap gives them up to 0.75 s to continue the return while the script checks altitude and spacing using fresh onboard positions. If tracking fails to recover or onboard positions go stale, the script requests a landing when the aircraft are upright and their rotation has slowed. If a spacing gap drops below 0.50 m, the script reports which aircraft are closest and how far they moved. It lands the formation at its current positions if every aircraft is upright and settled, every gap is at least 0.28 m, and the rotation is over or has yet to begin. In other spacing aborts it cuts all motors.

Run `.venv/bin/python cf14_wasd.py --check-formation --cf2 --cf13` to check radios, Vicon poses, and estimator convergence on the ground. If Vicon reports different headings while the noses are aligned, check the forward axes of the rigid-body definitions. Formation mode initializes headings from Vicon and fuses XYZ only by default. Use `--full-pose` to compare orientation fusion during a ground check.

In normal formation flight, a brief Vicon pose gap pauses new waypoints for up to one second. The aircraft finish their current waypoints and hold while the pilot checks spacing with fresh onboard estimates for the missing bodies. Controls resume after a steady stream of shared frames returns. The formation lands if the stream stalls, the estimates become stale or diverge, or tracking fails to recover.

Every flight attempt creates a timestamped CSV in `flight_logs/` and prints its full path when the script connects. The CSV records Vicon poses, onboard position and yaw estimates, pilot keys, commanded waypoints, and flight events on a common elapsed-time axis.

## Apple Vision Pro

Run `.venv/bin/python avp_swarm_v3.py --stock-flip` and connect in the Flight tab. The AVP Flip command and keyboard `p` use the same flip checks and recovery as the keyboard pilot. If a request starts height or spacing preparation, let the formation settle and send a fresh Flip command. A held Flip gesture requests one action.

The AVP pilot uses v2's movement directions, 0.50 m/s movement setting and 0.65 m/s backward setting. It takes off to 1.20 m, uses a 4 s home maneuver and a 10 s landing, and follows the keyboard pilot's altitude and formation limits. Use `--listen-test` to see headset commands without opening Vicon or a radio.

Home, Land and voice requests such as "move left 20 centimeters" or "kill the motors" arrive as commands. They run in order, and a move is at most 3 m. The formation takes off to 1.20 m and the limit is 1.50 m, so there are 0.30 m left to climb. A new hand gesture takes over from a running command.

### Backup keys on a laptop

On any Mac or Linux laptop on the same network, with the address `avp_swarm_v3.py` prints when it starts:

```bash
python3 laptop_keys.py 192.168.1.247
```

`w` `a` `s` `d` fly forward, left, back and right as the headset does, `r` and `f` up and down. Tap for a 20 cm step or hold to keep flying. Space hovers, `h` goes home, `l` lands, `p` flips and `k` cuts all motors. The first key takes control from the headset, which can then only hover, land and stop the motors. `g` or `q` gives control back, and so does 5 s without the laptop.

The lab PC's own keyboard is different. While `avp_swarm_v3.py` runs, **`s` there cuts the motors**, and `w` flies toward Vicon +X, which the headset and the laptop call right.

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
