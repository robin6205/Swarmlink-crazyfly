## Trimming Meloncopter Aug 5

The purpose of this test was to make the meloncopter hover at the desired equilibrium point (-2, 0, 2) by trimming the servo angles. Initially, the trims were set at (left, right) = (32, 6) but through 5 trials the winning trim values were (49, 13).

By adjusting these trim values, the mean servo angle inputs from the LQR controller were within a 1/4 degree of zero (the resolution of the servo). However to our surprise, the desired equilibrium point was not reached due to the non-zero mean pitch of the bicopter. The mean pitch was 4.285 degrees over the final 5 seconds of the trajectory. Because the LQR controller is trying to make the pitch zero, this results in -x steady state error.

There are different options to fix this issue, which I will discuss with Patrick tomorrow. Here are some ideas:

1. Add weights to the +x side of the bicopter to shift the CoM towards the +x direction. This is easy, but requires tuning the bicopter robot by, for example, adding washers to the bicopter until the bicopter can hover with zero mean pitch.
2. Re-derive the equivalent wrench for the case when the CoM lies in the -x direction. This amounts to the thrust adding a negative torque about the x axis. Then re-linearize the bicopter under this new actuation mapping to get a new LQR controller. The hovering equilibrium point will also need to change, as now the bicopter "hovers" with a non-zero pitch. We will need to estimate this -x offset and then check our math to get the equilibrium hovering point. This idea is interesting because nobody else has really explored putting the CoM not inbetween the motors.
3. In Vicon, rotate the bicopter object by 4 degrees so that when it is in steady-state, the bicopter will "think" it is in the correct pitch orientation. I don't like this idea because the IMU axes will be rotated from the Vicon object.
4. Physically rotate the mocap markers and crazyflie bolt by 4 degrees by adding an asymmetric spacer between the body of the bicopter and the legs it sits on. (I don't like this manually tuning idea but it is an option.)
5. Use integral error to fix the position error, leaving the pitch error alone.
6. Some other sort of adaptive controller, likely based on 2, which can account for the CoM being in the "wrong" position so that the position error is close.

I am leaning towards options 1 or 2. I know we discussed that we don't want to have to manually adjust the bicopter, but I think it would work pretty well and eliminate the need to redo any math or simulations.