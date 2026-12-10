# Changelog

AeroCore's versions, newest first. Before 0.41 AeroCore was not released; the detailed development log (in Traditional
Chinese) is [docs/HISTORY.zh-TW.md](docs/HISTORY.zh-TW.md), and each model's validation is in [docs](docs).

## 0.48.0: structures, geotechnics and construction materials for hdfv 0.31's civil engineering

- **Frame analysis for structures** (`api.frame`, see [docs/STRUCTURE.md](docs/STRUCTURE.md)):
  - Uniform loads along members (`MemberLoad`, `selfWeight`) as consistent nodal loads, with the peak moment inside a
    span (`peakForces`) counted in each member's usage.
  - `prepare`: a frame on its supports factored once, then solved for many load cases; with each member's stiffness
    scaled (`SLACK`: a broken member left in place carrying nothing) and a preload's geometric stiffness (the
    deflection theory of suspension bridges), the scale on both; `Modal.modes` on a prepared frame.
  - `Behaviour`: tension-only and compression-only members (cables, struts) and supports that lift off, found by
    re-solving; second-order analysis with the members' geometric stiffness (P-Δ).
  - `bucklingFactor` (the first elastic buckling factor) and `Modal` (natural frequencies and mode shapes with lumped
    masses), both by subspace iteration.
  - `Lattice`: a frame of cubes for block structures, solved without assembly by block-Jacobi conjugate gradients from
    the last answer, naming the pieces no support holds.
- **New package `api.structure`**: `Grades` (EN steel, rebar, strand, concrete classes, glulam), `MemberCheck` (EN 1993-1-1
  resistance and buckling), `RcSection` (EN 1992-1-1 and ACI 318 reinforced concrete sections), `Prestress`, `Cable`
  (parabola, catenary, Ernst, Irvine), `MovingLoads` (EN 1991-2 LM1, AASHTO HL-93, influence-line envelopes).
- **New package `api.geotech`** (see [docs/GEOTECH.md](docs/GEOTECH.md)): `Foundation` (Terzaghi, Meyerhof, Vesic bearing
  capacity, eccentric loads, settlement), `EarthPressure` (Rankine, Coulomb, wall thrust), `SlopeStability` (Bishop's
  simplified method and a critical-circle search), `Seepage` (Lane's creep, uplift under a dam's base).
- **New package `api.construction`**: `Crushing` (Bond's work index, Gaudin–Schuhmann), `CementKiln` (moduli, Bogue,
  calcination CO₂, kiln fuel), `MixDesign` (ACI 211.1 absolute volumes, Abrams' law, slump, adiabatic rise).
- **New package `api.road`** (see [docs/ROAD.md](docs/ROAD.md)): `Alignment` (straights, arcs and clothoids by the
  Fresnel integrals, stations to points and back, vertical profiles with parabolic curves), `GeometricDesign` (AASHTO
  2018 stopping sight, least radius, K values, superelevation runoff), `Pavement` (AASHTO 93 flexible and rigid design,
  serviceability lost to traffic, fourth-power ESALs), `CutFill` (average end area, prismoidal, mass haul),
  `TrafficSignal` (Webster's cycle and delay), `Barrier` (EN 1317 containment levels, ASI, working width).
  `GroundContact.Surface` gains `CONCRETE` and `WET_CONCRETE`.
- **New package `api.tunnel`** (see [docs/TUNNEL.md](docs/TUNNEL.md)): `RockMass` (RMR89, Q, GSI, stand-up time,
  Bieniawski's support), `Blasting` (Langefors–Kihlström burden, powder factor, USBM scaled-distance PPV, limits for
  green concrete), `Ventilation` (PIARC limits, jet fans, one-dimensional longitudinal flow, pollutant transport,
  Kennedy's critical velocity), `TunnelLighting` (CIE 88 zones).
- **New package `api.hydro`** (see [docs/HYDRO.md](docs/HYDRO.md)): `OpenChannel` (Manning, normal and critical depth,
  Froude number), `Weir` (USBR ogee crests and broad-crested weirs, piers' and abutments' contraction, orifices),
  `Reservoir` (a level-area table to storage and back, modified Puls routing), `Catchment` (rational method, SCS curve
  number runoff, Kirpich's time of concentration, a linear reservoir, base flow), `HydroTurbine` (Pelton, Francis and
  Kaplan by specific speed, their efficiency curves, Thoma's σ and the suction head, runaway and synchronous speeds),
  `Penstock` (losses, the pressure wave's speed, Joukowsky's and Michaud's water hammer, hoop stress), `DamStability`
  (USACE EM 1110-2-2100 sliding, resultant, heel and toe pressures with uplift and drains; an arch's ring stress) and
  `Breach` (Froehlich 2008 width, formation time and peak flow).
- **Game side**: `GroundLoads` lets a mod watch block cells; `PartVehicle.groundLoads()` gives the force each vehicle put
  on each watched cell in its last tick. Read only: the step is unchanged.
  `WorldTerrain.VehicleResolver`: a mod's rule for what blocks are may also be told which vehicle's tools ask (a
  machine's grade control); each vehicle's terrain caches its own cells. Blocks tagged `aerocore:ground/concrete` are
  concrete pavement to wheels (`GroundContact.Surface.CONCRETE`, wet in the rain), `aerocore:ground/worn` worn pavement
  (`Surface.WORN`: a quarter more rolling resistance).
- Tests: `StructureFrameTest`, `StructureTest`, `GeotechTest`, `ConstructionTest`, `RoadTest`, `TunnelTest`,
  `HydroTest`; GameTest `aRestingBallPressesItsWeightOnTheWatchedCell`.

## 0.47.0: handling calculations for hdfv 0.30's factories and logistics

- **New package `api.handling`** (pure Java, see [docs/HANDLING.md](docs/HANDLING.md)):
  - `MotionProfile`: rest-to-rest moves under a speed, acceleration and optional jerk limit (trapezoid or seven-segment
    S-curve, short moves as triangles), exact position, speed and acceleration at any time, and `stretchedTo` for
    moves that must take longer.
  - `AxisMove`: several axes moved together, the slowest setting the time.
  - `SerialArm`: a six-axis arm with a spherical wrist. Forward kinematics, every link's frame, the analytic inverse
    with all its solutions (up to eight) inside the joint limits, the nearest solution to the current angles (which
    also settles a wrist singularity), synchronized joint moves, and the payload a wrist takes at an offset.
  - `StackerCycle`: a stacker crane's single and dual command cycles after FEM 9.851.
  - `BeltConveyor`: a belt's drive force and power after DIN 22101's simplified method (length coefficient from its
    table).
  - `OverheadCrane`: hoist and travel power, hoist speed from a motor, the hook's swing period and the acceleration
    that leaves it still.
- **`api.manufacture`**: die casting's locking force and shot cycle (`Casting.lockingForceN`, `dieCycleS`); blanking,
  bending and drawing forces (`SheetForming`); a tandem press line's strokes per minute (`PressLine`).
- Tests: `HandlingTest`, `SerialArmTest` (2000 random poses round-trip through the inverse), `PressAndDieTest`.

## 0.46.0: mesh tools for hdfv 0.29's modelling overhaul

- **New shapes in `api.mesh.MeshBuilder`**:
  - `chamferedBox` (26 quads: inset faces, 45° edge strips, corner triangles) for bevelled hard edges.
  - `polygon` (any planar outline, convex or not, wound to face a given direction) and `triangulate` (2D ear clipping,
    either winding).
  - `torus`; `sweep` (any profile along a path: mitred bends, parallel-transported frame, optional end caps, closed
    loops) for rolled sections, pipe runs, handrails, cooling tubes and bellows.
  - `loft(rings, closedRings, capEnds, color, creaseDegrees)`: lofts through equal-sized rings of points.
- **`MeshOps.dent`**: seeded, repeatable dents for wrecks; only pushes inwards, moves shared corners together so faces
  stay joined.
- Tests: `MeshShapesTest` checks every solid is closed, faces out, and matches its volume worked by hand (chamfered box,
  Pappus torus, mitred bend, frustum).
- **`api.mesh.Clearance`**: a review tool that finds pipes crossing each other or running through solids in a model.
  - While `Clearance.record` runs, every `MeshBuilder` also keeps simple shapes: a pipe for each tube and sweep, a rod
    for each lathe and cylinder (a long slender one counts as a pipe), a box for each box or chamfered box, three slabs
    for a rounded box. Each remembers the model code that drew it.
  - `Clearance.check` reports pipes crossing pipes or rods mid-way along both (an overlap reaching an end is a joint),
    and pipes running through boxes. Solids against solids are not checked. Off by default: nothing is kept outside a
    recording.
  - Tests: `ClearanceTest`.
- **`client.PartWeathering`**: a vehicle mod's worn or wrecked look of parts (hdfv's wrecks). Registered once; each frame
  `PartVehicleRenderer` asks it for every part's look (0: as built, the shared bake as before); any other look is baked
  once per vehicle, part and look from the part's mesh as the mod changes it (finishes, colours, dents, quads left out),
  with a seed of the vehicle's and the part's. Until that bake is done the part is drawn as built. Nothing changes for
  a vehicle mod that registers none.
- **The demonstrators redrawn** (`client.DemoFittings`; the test hull, planing boat, platform and probe): hulls lofted
  through rings that keep the sheer corners (a plain fan of rays cut them by centimetres), normals smoothed across the
  bilges, rubbing strakes and cleats; propellers of lofted blades (the B-series' widest chord 2.073·(Ae/A0)·D/Z, each
  section at its pitch angle, thinning and skewed towards the tip) on a hub with a spinner, four blades on the planing
  boat as its B4-70; NACA 0012 rudders on their stocks with tillers, hung from brackets; the shafts out of the stern post
  or under the transom on a strut; the platform's deck chamfered with a toe rail, its floats smooth with fender bands and
  collars where they pass through the deck, its propeller in a pod on a strut; the probe at twice the resolution. Built
  once instead of boxes each frame. Physics unchanged.

## 0.45.0: M1–M7 — exotic piston layouts, n-turbo forced induction, dynamic storms, VFX, tethers & aerospace

- **M1 — Exotic piston kinematics, superchargers & `turboCount` (1..12)** (`CrankKinematics`, `TwoStrokeScavenging`,
  `Supercharger`, `EngineRuntime`, `Friction`, `PistonEngineNoise`):
  - Added kinematics, balance, firing intervals, and procedural acoustics for five exotic piston layouts:
    `DELTIC` (opposed-piston triangular 2-stroke), `H_ENGINE` (twin-crank horizontally opposed), `SPLIT_SINGLE`
    (twingle shared combustion chamber), `U_ENGINE` (twin-parallel crankshafts), and `X_ENGINE` (four-bank cruciform).
  - Added six forced-induction configurations (`TURBO`, `TWIN_TURBO`, `ROOTS`, `TWIN_SCREW`, `CENTRIFUGAL`,
    `TWINCHARGED`) plus configurable parallel `turboCount` (`1..12`) with parasitic drive loss and map scaling.
- **M2 — Moving storm cells, turbulence, swell & local visibility** (`api.weather.StormCell`, `StormField`,
  `AtmosphericTurbulence`; `WorldStorms`, `WeatherCommands`, `WorldWind`, `WorldAir`, `SeaSurface`, `FieldLamps`,
  `StormClientEffects`):
  - Added `SQUALL`, `SUPERCELL`, `FOG_BANK` (`topY = 230`), and `GALE` storm cells with advection, wind shear,
    crosswind decomposition, Dryden turbulence, storm-coupled sea swell, Koschmieder local fog visibility,
    wind-slanted rain, delayed thunder, and Nexrad reflectivity grid (`radarGrid` / `radarColorArgb`).
  - Added `/aerocore weather <spawn|clear|list|natural>` commands.
- **M3 — Exhaust vacuum plumes & condensation / plasma sheaths** (`PlumeRenderer`, `VaporConeRenderer`):
  - Added 10-argument `PlumeRenderer.draw(..., expansionFactor)` for radial vacuum bell-plume expansion (`0.75×..4.5×`)
    with Mach shock diamonds; added `VaporConeRenderer.drawVaporCone` (Prandtl-Glauert transonic cone) and
    `VaporConeRenderer.drawPlasmaSheath` (hypersonic reentry bow shock).
- **M4 — Winch tether physics** (`api.physics.TetherForce`):
  - Added generic damped elastic steel-cable tether force model supporting terrain anchor points and vehicle-to-vehicle
    towing loads via `PartVehicle.addEntityLoad`.
- **M7 — Near-space atmosphere, liquid rockets & reentry heating** (`Atmosphere`, `api.engine.LiquidRocket`,
  `api.engine.ReentryHeat`, `SkyRenderer`):
  - Extended US76 `Atmosphere` smoothly to 120 km lower thermosphere (bit-identical `<= 32 km`), adding inverse-square
    `gravityAt`, `gameAltitudeToGeoM`, and `spaceSkyFactor`.
  - Added `LiquidRocket` (`LOX_RP1`, `LOX_LH2`, `LOX_LCH4` isentropic De Laval nozzle altitude compensation) and
    `ReentryHeat` (Sutton-Graves convective stagnation flux, Stefan-Boltzmann radiation, PICA ablation, radio blackout).
  - Added configurable `SkyRenderer.setSpaceAltitudes(stratY, karmanY)` with `lastSpace` sky-mesh cache invalidation.
- **Compatibility**: Existing 0.44.0 saves and blueprints load unchanged.

## 0.44.0: M1–M6 — perf, electric/hybrid/fuel-cell, agri/forestry, submarines, avionics & rail

- **M1 — Multi-vehicle physics performance & joint interpolation** (`ContactSolver`, `WorldObstacles`, `WorldGround`,
  `WorldTerrain`, `JointDrive`, `ToolCutter`, `VehiclePose`, `PartVehicle`):
  - Enlarged `ContactSolver.BoxIndex` LRU cache from 8 to 64 with hit-to-front promotion (eliminating cache thrashing
    when 16+ vehicles step concurrently) and replaced boxed `HashMap<Long, ArrayList<Integer>>` with primitive
    open-addressing tables.
  - Added `Heightmap.Types.MOTION_BLOCKING` clamping, full-cube fast path, and per-sphere obstacle collection
    (`WorldObstacles.collectForSpheres`) with `LongOpenHashSet` deduplication and 1-block neighbor ring for internal-edge
    suppression, avoiding scanning giant hollow crane-boom AABBs.
  - Rewrote `WorldGround` with scalar Amanatides–Woo DDA, cached full-cube checks and zero-allocation slab clipping
    (falling back to vanilla `VoxelShape.clip` for non-full/sloped blocks or near-zero hits).
  - Replaced boxed maps/sets in `WorldTerrain` (FastUtil `Long2ObjectOpenHashMap` + early air skip) and
    `ToolCutter.face` (primitive open-addressing table); checked `speed > 0` before terrain lookups in `ToolCutter.edge`.
  - Added zero-allocation `VehiclePose.matches(double[])` and lazy cached static `partSubtree(int)` reused by
    `JointDrive.subtree` whenever no fuel/cargo sits inside the joint's subtree.
  - Tracked `syncedJoints` and shifted `clientJoints` each client tick (`advanceClientJoints`) so stopped joints settle
    cleanly; cached `interpolatedPose` per `partialTick` and added zero-allocation `PartVehicle.jointValue(int, float)`.
- **M2 — Electric vehicles, hybrids & hydrogen PEM fuel cells** (`api.power.TractionBattery`, `FuelCell`; `BatteryPart`,
  `TractionMotorPart`, `InverterPart`, `FuelCellPart`):
  - Shared named DC `electricBuses` across `VehicleState` / `PartStep` / `VehicleDynamics` (dispatchable & fixed external
    sources, proportional demand sharing, dynamic brake resistor dump), reused directly by M4 submarines and M6 rail.
  - LFP, NMC, solid-state and lead-acid OCV/internal-resistance/thermal battery packs; PEM hydrogen fuel-cell polarization
    curve with air-compressor ramp; `PartVehicle` battery SoC sync and external charging API (`chargeBatteries`).
- **M3 — Agriculture & forestry** (`api.earthmoving.Tillage`, `Forestry`; `PtoShaftPart`, `AgriToolPart`):
  - ASABE D497.7 soil tillage draft and vertical suction; Kivimaa / Koch wood cutting & chipping power with smooth low-rpm
    feed-rate scaling (`speedRatio = clamp(absW / 56.55, 0, 1)`) eliminating low-speed `1/ω` stall singularities.
  - Added `Coupling.Kind.THREE_POINT` and `Coupling.exchangePto` cross-vehicle ISO 500 PTO speed/load exchange in
    `PartVehicle`.
- **M4 — Submarines & maritime** (`api.damage.PressureHull`, `api.acoustics.Sonar`, `BallastTankPart`, `HullPart`):
  - Ring-stiffened cylindrical pressure-hull rating combining Windenburg–Trilling lobar buckling, membrane hoop yield and
    Merchant–Rankine interaction (`crushDepthM`, `testDepthM` SF 1.5, `operatingDepthM` SF 1.8) plus Torricelli orifice
    flooding.
  - Thorp (1967) seawater acoustic absorption, active/passive sonar equations, Doppler shift and `PingVoice`.
  - `BallastTankPart` kingston flood/vent, Boyle's-law HP compressed-air emergency blow and surface compressor recharge;
    submerged `depthM` & `hydrostaticPressurePa` diagnostics on `HullPart` (`SURFACE` hulls untouched).
- **M5 — Advanced avionics & autopilot** (`api.avionics.RadioNav`, `FlightPlan`, `Autopilot`, `Alerts`; `AvionicsPart`):
  - ICAO ILS (`±2.5°` localizer, `±0.7°` `3.0°` glideslope) and VOR/DME receivers; waypoint cross-track error / wind
    correction angle and JSON persistence.
  - Park–Deyst–How L1 lateral path guidance, PID `HDG` / `ALT` / `VS` / `IAS` / `APP` and 4-axis helicopter `HOVER` hold
    (`HVR`); GPWS/stall `Alerts` and `WarningVoice`.
- **M6 — Rail & tracked rail vehicles** (`api.rail.TrackCurve`, `WheelRail`, `TrainResistance`, `AirBrake`;
  `api.acoustics.RailNoise`; `BogiePart`):
  - Multi-gauge (`1000` / `1067` / `1435` / `1520 mm`) cubic Hermite track geometry with cant & switches; Polach–Kalker
    creep adhesion, Klingel wavelength and Nadal `L/V` flange derailment ratio; Davis / AREMA train resistance;
    fail-safe Westinghouse air-brake pipe propagation (`5.0 → 3.5 → 0 bar`).
  - `RailNoise` rolling hum, double-tap rail-joint clack, 3-chime horn and brake hiss; `Coupling.Kind.RAIL_COUPLER`
    (`railCoupler(...)`) forwarding MU throttle and `brake_pipe_bar`.
  - Live-QA fix in `BogiePart`: replaced single centreline vertical ray with `2 × axles` independent left/right
    wheel–rail spring-damper rays for full roll/pitch stiffness, and clamped applied low-speed lateral flange
    centring force (`±0.25·N` below `1.5 m/s`, `±0.85·N` above) while retaining raw `WheelRail.forces` Nadal `L/V`
    diagnostics so off-centre spawns seat gently instead of tipping over.
- **Verification**: `:physics:test` **841/841**, `:cfd:test` **5/5**, `:neoforge:runGameTestServer` **67/67**,
  `:neoforge:verifyReleaseJar` passed; verified live via hdfv AutoShot (`AeroCore 027 QA`); saves from 0.43 load unchanged.

## 0.43.0: heavy machinery

- Joints inside a vehicle: a part can turn or slide on its joint (a boom, a stick, a slewing ring, a centre hinge, a
  telescope, a mast, a dump body), carrying what is mounted on it. The vehicle stays one rigid body whose mass,
  inertia, collision, seats, decks, holds and tanks follow the joints; the links' momentum is kept, so slewing the
  upper turns the undercarriage back. A joint is driven within its actuator's reach and gives way beyond it.
- Hydraulics: circuits by name, pumps (fixed, pressure-compensated, power-limited) loading the engine, rams, slew drives,
  motors and winches sharing the flow; calculations in `api.hydraulic`.
- Tracks and roller drums: road wheels on the ground, traction from the soil's shear, skid steering, sinkage and
  compaction resistance; smooth and padfoot drums with their vibration.
- Tools and terrain: blades, bucket lips, teeth, milling drums and cutterheads cut the ground cell by cell
  (`api.ground.Terrain`); the forces resist the machine and the cut volumes go to the vehicle mod, which edits the world.
- Ropes: a rope coupling with a length a winch reels, reeving over a boom's sheaves, the tension back on the winch; a
  hook block hung from a fixed anchor (a tower crane's trolley).
- Calculations: soil cutting, bucket and blade capacities, rock cutting, disc cutters, piling, compaction, hot mix
  cooling and concrete maturity (`api.earthmoving`); wire ropes, reeving, outrigger stability and load charts
  (`api.lifting`); hydraulic pump and track noise (`api.acoustics`).
- A vehicle without joints, tools, hydraulics or ropes steps exactly as in 0.42; saves from 0.42 load unchanged.

## 0.42.0: wear, damage and cargo

- Part conditions: a part names what wears out or gets damaged (an axle's tyres, brakes and suspension; a wing's
  structure); the vehicle keeps each from 0 (new) to 1 (failed), saved by part and name and synced to clients. Parts read
  them to lose performance and add their own wear; the game adds damage and repairs.
- Damage calculations (`api.damage`): impact energy and its split between parts, lining and tread wear, running life,
  Larson-Miller creep, Miner fatigue, corrosion rates by metal and exposure, occupants' risk by change of velocity,
  flooding through a hole.
- The runtime parts can wear (off unless the vehicle mod asks): axles, landing gear, gearboxes, transfer cases, wings,
  control surfaces, propellers, rotors, motors, bodies, frames.
- Cargo holds: a part's holds carry a mass the game sets, as a point mass with its weight.
- `PartVehicle.Hurt`: attacks, explosions, fire and lava reach the vehicle mod as an event.
- Sloped blocks: a block can give wheels the plane of its top (`SlopedGround`), so a road ramp is a slope to them and
  not a flight of small kerbs.
- A vehicle without conditions or cargo steps exactly as in 0.41; saves from 0.41 load unchanged.

## 0.41.0: first public release (beta)

- Licence: LGPL-3.0-only (with the GPL v3 it builds on); the MDK template's files stay MIT.
- Development code is out of the release JAR: AutoShot, the development window and `/aerocoredev` are a separate,
  never released mod (`aerocore_devtools`, for the development runs), the GameTests are their own source set, and
  `verifyReleaseJar` checks the JAR.
- Simplified Chinese (zh_cn), made from Traditional Chinese with OpenCC and a table of mainland terms
  (`scripts/zh_cn.py`).
- Mod metadata: authors, links, logo; English, Traditional and Simplified Chinese READMEs.

## Before the release

- 0.40: metallurgy and electrochemistry (formation enthalpies, Hess, Faraday electrolysis, arc furnace, aluminothermics,
  Kroll, Pidgeon, mineral grades), methanol synthesis.
- 0.39: "beautify" shading (normal maps, lamp glow, contact shadows, warmer block light), faster part drawing.
- 0.38: field lamps (runway and approach lights, PAPI, visibility), air data, vehicle tracks.
- 0.37: synthesized sound (DSP, ISO 9613 propagation, Doppler, sonic booms, rooms, engine, turbine, rotor, tyre, wind
  and impact sources; streaming, EFX), far sounds; a fix for chunk unloading hanging the save on shutdown.
- 0.36: couplings (fifth wheel, ball hitch) and telescopic legs.
- 0.35: machining calculations (tool life, grinding, gears, broaching, sawing, threading, riveting, EDM, ECM, laser,
  plasma, waterjet, gases, air separation); 0.35.1 road aero kits calibrated against production cars.
- 0.34: refit (vehicles changed where they stand) and road aero kits.
- 0.33: twisting frames, beam FEM, hardpoint suspension kinematics, air springs, rear steer, clearance;
  0.33.1 the development window on another monitor without focus.
- 0.31 to 0.32: runtime textures (stickers), restyle and place.
- 0.29 to 0.30: part meshes, baking, ambient occlusion, part shaders, interiors, glass, lamps, moving pieces, downwash,
  ground marks, rotor wash.
- 0.28: gas dynamics, solid rockets, hydrogen storage, supersonic inlets, ramjet, scramjet, pulsejet, afterburner,
  turbo-ramjet; very fast vehicles.
- 0.26 to 0.27: power (motors, batteries, cables, belts, line shafts, steam), petroleum (assays, distillation, FCC,
  reforming, cracking, reservoirs, pumping, drilling, operating conditions), diesel and turbocharging, vehicle tanks.
- 0.25: manufacturing (ISO 286 tolerances, cutting, casting, forming, joining, composites).
- 0.24: drivetrain constraint solver, ground rays, tyres, suspension, brakes, axles, landing gear, gearboxes.
- 0.23: modular bodies and hulls, mounts, towing tank; planing deadrise and whisker spray.
- 0.22: airfoils, wings, air propellers, helicopter rotors; 0.22.1 a vehicle's physics error stops only that vehicle.
- 0.21: turbofan and free turbine.
- 0.20: AeroCore becomes a calculation API; part designs move to High Degree of Freedom Vehicles.
- 0.18 to 0.19: piston engine cycle simulation and the single-spool turbojet.
- 0.17: part-based vehicles (blueprints, `VehicleDynamics`, `PartVehicle`).
- 0.16: world-wide wind, natural seas, physical sky, flight atmosphere, ground vehicle physics.
- 0.9 to 0.15: wave regions, irregular and second-order seas, wakes, foam, coasts, sea wind, planing boats, vanilla
  boat physics, sea rendering.
- 0.4 to 0.8: six-degree-of-freedom bodies, buoyancy, contacts, Airy waves, propellers, wave radiation, heat.
