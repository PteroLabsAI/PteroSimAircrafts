# Omnicopter (omnicopter)

A JSBSim model of ETH Zurich's Omnicopter: a 0.45 m cube of carbon tubes, 0.892 kg, with eight fixed-pitch propellers that
turn both ways. Their shafts point eight different ways, so the vehicle can push and turn along every axis and hover at any
attitude, on its side or upside down. Its mass, motors and propellers are those Dario Brescianini identified in his PhD thesis
(ETH Zurich, 2018, chapter 4). `NOTICE` names every source.

```
omnicopter.xml     main file
Metrics.xml        reference area of the frame's drag, size
Mass.xml           0.892 kg, inertia
Gear.xml           three contacts on each of the cube's eight corners: it can land on any side, edge or corner
Aero.xml           the frame's drag
Propulsion.xml     eight motors in PX4's order, which is the thesis's
Engines/           titan_2208 (brushless DC motor), graupner_3d_8x45 (propeller that turns both ways)
Battery.xml        4S 1800 mAh LiPo pack (sidecar)
Batteries/         LiPo: the cell's resting volts by charge (sidecar)
Controls.xml       autopilot outputs -> motors, backwards to forwards (sidecar)
Sensors.xml        imu / barometer / gps (sidecar)
Visual.xml         meshes/: cage, two propellers, chase camera (sidecar)
firmwares/         ardupilot_omnicopter.param and .lua (ArduCopter), px4_omnicopter (PX4 airframe)
```

## Run it

ArduCopter flies it as what it is, on its scripted 6-DoF frame: `firmwares/ardupilot_omnicopter.param`, with the mixer in
`firmwares/ardupilot_omnicopter.lua`. PteroSim's Manual starts it (`pilot="arducopter"`). It moves and holds its place without
leaning, and takes off the way up it lies, on its side or upside down too. The physics rate must be at least 240 Hz: slower,
it shakes once turned over. Command it by position or velocity: a MAVLink attitude target (`SET_ATTITUDE_TARGET`) stops
ArduCopter on this frame (`AC_AttitudeControl_Multi_6DoF`).

| key | mode | the Omnicopter |
|---|---|---|
| 1, 2 | AltHold, Loiter | keeps the attitude Acro left it in |
| 3 | Acro | the sticks turn it over, its thrust stays straight up |
| 4 | Stabilize | levels when switched to in the air |
| 5, 6 | RTL, Land | levels and comes down |

PX4: install `firmwares/px4_omnicopter` as `etc/init.d-posix/airframes/19601_pterosim_omnicopter` in PX4's SITL root and start PX4
with `PX4_SIM_MODEL=pterosim_omnicopter`. PX4's multicopter controller pushes along the vehicle's own up axis only, so under it
the Omnicopter leans to move, as an ordinary multirotor.

A propeller that turns backwards needs PteroLabs' JSBSim: the stock one ignores `<bidirectional>` and stops it at zero.

## Where the numbers come from

| group | value | source |
|---|---|---|
| mass, inertia | 0.892 kg; 0.0116, 0.0113, 0.0113 kg m² | thesis, table 4.1 |
| layout | motors 0.184 m from the centre, shafts by eq. (4.12); 0.45 m edge | thesis, section 4.3 |
| propeller | Graupner 3D 8x4.5, symmetric; 4.721e-06 N and 6.976e-08 N m per (rad/s)², the same both ways | thesis, table 4.2, Fig. 4.8 |
| loss in flight | 14.2 % of the thrust, 19.5 % of the torque | thesis, p. 83 |
| thrust and power against the advance ratio | shape of APC 8x4E, ending at J = pitch/diameter | UIUC propeller database; no data exist for a symmetric propeller |
| rotor drag in the disk's plane | 0.646 of the thrust per unit of mu | taken over from crazyflie_bl |
| motor | 1160 rpm/V, 0.243 ohm, 0.147 A at no load; rotor 3.41e-05 kg m² | thesis, tables 4.1 and 4.3 |
| full command | 1151 rad/s: 6.25 N on the stand, 5.4 N with the losses in flight | thesis, table 4.1 |
| battery | Thunder Power TP1800-4SM70 | thesis, p. 64; its resistance and the avionics' draw are chosen |
| frame drag | Cd 1.1 on 0.0706 m², the mesh's mean silhouette | Hoerner, cylinders across the flow |

It hovers for about nine and a half minutes on a full pack; the thesis reports about seven. The speed controllers' own losses are not
modelled, nor is their slower open-loop start each time a motor reverses.
