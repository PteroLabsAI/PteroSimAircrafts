# PteroSimAircrafts

A collection of configurable aircraft models for PteroSim. Each directory contains a
JSBSim flight-dynamics definition, control bindings, visual meshes, and, where needed,
an autopilot profile. PteroSim reads these files when spawning a configurable aircraft.

## Installing into a PteroSim release

Clone or unpack this repository as `PteroSimAircrafts` **at the root of an unpacked
PteroSim release**. It must sit next to `Binaries`, `Content`, and `Plugins`, not inside
any of them:

```text
PteroSim-vX.Y.Z-Windows/
└── PteroSim/
    ├── Binaries/
    ├── Content/
    ├── Plugins/
    └── PteroSimAircrafts/  ← this repository
        ├── x500/
        ├── F450/
        └── ...
```

The directory name matters: PteroSim uses it as the lookup directory for user-authored
aircraft. Restart PteroSim, or respawn the aircraft, after replacing or updating files
so JSBSim loads the new definition.

## Aircraft

| Preview | Directory | Model | Summary |
| --- | --- | --- | --- |
| <img src="docs/previews/advanced_plane.jpg" width="320" alt="Fixed-wing aircraft"> | `advanced_plane` | Fixed-wing aircraft | A pusher-prop aircraft with wheeled landing gear, elevons, rudder, and flaps. |
| <img src="docs/previews/B52.jpg" width="320" alt="Boeing B-52 Stratofortress"> | `B52` | Boeing B-52 Stratofortress | An eight-jet aircraft with tandem main gear, ArduPlane and PX4 profiles, Manual flying the ArduPlane one, and approximate B-52F flight dynamics derived from FlightGear. |
| <img src="docs/previews/c172p.jpg" width="320" alt="Cessna 172P Skyhawk"> | `c172p` | Cessna 172P Skyhawk | A four-seat single-piston trainer with tricycle gear, flaps, and PX4 and ArduPlane profiles; its meshes are FlightGear's c172p. |
| <img src="docs/previews/explora.jpg" width="320" alt="eXplora Tailsitter VTOL"> | `explora` | eXplora Tailsitter VTOL | A 3D-printed dual-motor tailsitter flying wing with two elevons, built from the open-source eXplora design files, with ArduPlane and PX4 profiles. |
| <img src="docs/previews/F450.jpg" width="320" alt="DJI F450"> | `F450` | DJI F450 | A baseline quadcopter using an F450 frame, DJI E305 motors, and 9450 propellers. |
| <img src="docs/previews/ingenuity.jpg" width="320" alt="Ingenuity Mars Helicopter"> | `ingenuity` | Ingenuity Mars Helicopter | NASA's coaxial Mars helicopter: two counter-rotating rotors with their own swashplates on one mast, four legs, NASA's own 3D model as its meshes, an ArduCopter dual-helicopter profile; meant for a Mars scene. |
| <img src="docs/previews/omnicopter.jpg" width="320" alt="Omnicopter"> | `omnicopter` | Omnicopter | ETH Zurich's cube with eight propellers that turn both ways, so it can hover at any attitude, on its side or upside down; mass, motors and propellers from the prototype's measurements in Brescianini's thesis, an ArduCopter profile that turns it over in flight, and a PX4 one that flies it level. |
| <img src="docs/previews/orca.jpg" width="320" alt="Orca"> | `orca` | Orca | An unmanned version of NASA's Quiet Single Main Rotor helicopter: a six-blade articulated rotor, a turboshaft, NOTAR-principle anti-torque with a thruster sleeve that turns with the pedals, meshes built from NASA's OpenVSP model, and an ArduCopter helicopter profile. |
| <img src="docs/previews/quiver.jpg" width="320" alt="Arrow Air Quiver"> | `quiver` | Arrow Air Quiver | Arrow Air's 25 kg open-hardware quadcopter with its CAD as meshes, Hobbywing X6 Plus G2 motors, the 14S Tattu 4.0 pack modelled from Tattu's data, a SIYI A8 mini gimbal and Arrow's own ArduCopter parameters. |
| <img src="docs/previews/quadtailsitter.jpg" width="320" alt="Quad tailsitter"> | `quadtailsitter` | Quad tailsitter | A tailsitter VTOL: it takes off and lands vertically, then flies forward like a fixed-wing aircraft. |
| <img src="docs/previews/SectorD5.jpg" width="320" alt="HGLRC Sector D5"> | `SectorD5` | HGLRC Sector D5 | A 0.74 kg 5 inch freestyle FPV quad: T-Motor F40 Pro IV motors, Gemfan three-blade propellers and a 6S 1300 mAh pack, drag and propeller computed in OpenFOAM, a DJI O4 Pro and a GoPro as fisheye cameras, an ArduCopter profile and Betaflight's motor order. |
| <img src="docs/previews/standard_vtol.jpg" width="320" alt="Standard VTOL"> | `standard_vtol` | Standard VTOL | A fixed-wing VTOL with four lift rotors and a separate pusher propeller. |
| <img src="docs/previews/stork.jpg" width="320" alt="Stork"> | `stork` | Stork | A six-seat air taxi modelled on NASA's Quadrotor reference vehicle: four articulated rotors on one cross-shafted drive, two turboshafts, collective control only, meshes built from NASA's OpenVSP model in four liveries, and an ArduCopter quad profile. |
| <img src="docs/previews/tiltrotor.jpg" width="320" alt="Tiltrotor"> | `tiltrotor` | Tiltrotor | A convertible aircraft with tilting nacelles: rotor mode for take-off and fixed-wing mode for forward flight. |
| <img src="docs/previews/typhoon_h480.jpg" width="320" alt="Yuneec Typhoon H480"> | `typhoon_h480` | Yuneec Typhoon H480 | Yuneec's 1.95 kg camera hexacopter: skids PX4 raises in flight, the CGO3+ camera on a three-axis gimbal, the POWER 4 pack and a PX4 profile; its meshes are rebuilt from PX4's Gazebo Classic model. |
| <img src="docs/previews/x1_skyracer.jpg" width="320" alt="X1 SkyRacer"> | `x1_skyracer` | X1 SkyRacer | Mac McAlpine's two-seat flying car race design for X1 Racing: a propane series hybrid with eight lift fans in four coaxial ducts, two pushers and no control surfaces, with ArduPlane and PX4 profiles. |
| <img src="docs/previews/x500.jpg" width="320" alt="X500"> | `x500` | X500 | An X500 quadcopter with a CGO3 camera gimbal, PX4 and ArduPilot profiles, and a Python manual-flight pilot. |
| <img src="docs/previews/ZLT-NT.jpg" width="320" alt="Zeppelin NT"> | `ZLT-NT` | Zeppelin NT | A Zeppelin NT airship with three steerable engine nacelles, plus manual and automatic flight scripts. |

## Contents of an aircraft directory

The main XML file (`<model>.xml`) assembles a JSBSim model from mass, aerodynamic,
landing-gear, engine, sensor, and control definitions. `Visual.xml` references the
meshes in `meshes/` and describes their moving parts. Additional files provide the
control, sensor, and supported-autopilot configuration for the model.

Third-party licences and notices remain in the directories of the relevant aircraft.

## Credits

- `B52` adapts Lee Elliott's FlightGear B-52F flight dynamics, exterior mesh, and livery. The mesh is
  repainted as NASA's NB-52B X-15 launch aircraft and carries its wing pylon.
  [B52/NOTICE](B52/NOTICE) records the sources and licences.
- `explora` is derived from the [eXplora Tailsitter VTOL](https://github.com/robustini/eXploraVTOL) by
  Marco Robustini (concept design, tuning and flight tests), Davide Silimbani (3D design), Roberto Casoni,
  Edoardo Nunzi, Lorenzo Franco, Antonios Antzoulatos and Brandon MacDougall, licensed under the GNU GPL v3.0.
  Its geometry and meshes come from that project's STEP files, its masses from the 3MF projects and bill of
  materials, and its ArduPlane setup from the published parameter file. `explora/NOTICE` lists every source.
- `c172p` joins JSBSim's c172p flight model (GNU LGPL) and FlightGear's c172p meshes by David Megginson and
  the c172p team (GNU GPL). `c172p/NOTICE` lists every source.
- `ingenuity` is a JSBSim model built from NASA's published rotor geometry (NASA/TM-20240001510 and the Koning,
  Johnson and Grip AIAA paper), with NASA's own [Ingenuity 3D model](https://science.nasa.gov/resource/mars-ingenuity-helicopter-3d-model/)
  (NASA/JPL-Caltech, under the NASA media usage guidelines; NASA does not endorse PteroSim) as its meshes.
  `ingenuity/NOTICE` lists every source.
- `orca` is a JSBSim model of an unmanned version of NASA's Quiet Single Main Rotor helicopter (QSMR), written from
  NASA's published design data (Johnson 2020, Ventura Diaz et al. 2022, NASA/TM-20210017971) and published NOTAR papers,
  with meshes built from NASA's OpenVSP model of it (NASA does not endorse PteroSim). `orca/NOTICE` lists every source.
- `quiver` is derived from Arrow Air's [Project Quiver](https://github.com/Arrow-air/project-quiver), licensed
  under the CERN Open Hardware Licence v2, Strongly Reciprocal (CERN-OHL-S-2.0), and is distributed under it.
  Its meshes come from that project's STEP files, its geometry and masses from its CAD and Dev-Kit report, and its
  ArduCopter setup from its parameter file (Arrow Air does not endorse PteroSim). `quiver/NOTICE` lists every source.
- `SectorD5` is a JSBSim model of a quadcopter on HGLRC's Sector D5 frame, with meshes drawn for it from shop photographs and the
  makers' dimensions (the makers do not endorse PteroSim). `SectorD5/NOTICE` lists every source.
- `x1_skyracer` is a JSBSim model of Mac McAlpine's [X1 SkyRacer](https://buildflyingcars.com/x1-skyracer/), the race
  design for [X1 Racing](https://x1racing.com), open at [its repository](https://github.com/projectmaximumboost/x1skyracer).
  Its meshes and livery come from the designer's flight model kit and are used with the designer's permission (X1 Racing
  does not endorse PteroSim). `x1_skyracer/NOTICE` lists every source.
- `stork` is a JSBSim model of NASA's six-seat Quadrotor reference vehicle in its turboshaft version, written from
  NASA's published design data (Silva et al., AIAA 2018-3847; Johnson, Silva and Solis 2018; NASA's NDARC files) with
  meshes built from NASA's OpenVSP model of it (NASA does not endorse PteroSim). `stork/NOTICE` lists every source.
- `X15` and `X15_ventral`'s body and control-surface meshes are derived from [North American X-15 Plane](https://sketchfab.com/3d-models/north-american-x-15-plane-bf491206ba844282949734b48b938c53)
  by cmoreau, licensed under CC BY 4.0. The landing gear is modelled after NASA's
  reports and photographs of the aircraft (NASA does not endorse PteroSim). `X15/NOTICE` and `X15_ventral/NOTICE`
  list every source.
