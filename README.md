# Dirt Bike — a Vintage Story mod (1.22)

Rideable off-road vehicles built for covering big distances fast, with forgiving arcade physics: a dirt bike, a big
enduro (adventure bike) and a sport ATV (quad). They ride blocky terrain like smooth dirt on long-travel suspension,
carry momentum up 2 and 3 block steps, hang in the air off real ramps, feel hills and different surfaces, slide when
they run out of grip, ford shallow water and skim short stretches of deep water at boost speed, plow through foliage,
and shrug off crashes.

## In game

**The vehicles**
| | Dirt Bike | Enduro | Sport ATV |
|---|---|---|---|
| Top speed / boost (blocks/s) | 28 / 44 | 35 / 53 | 27 / 42 |
| Character | light, the best jumper | heavy and planted at speed, lower jumps (about 2.8 blocks full jump), levels out quickly in the air | no lean (the body rolls a little outwards and follows side slopes), the rear steps out in hard turns, keeps some grip on ice |
| Seats | rider + passenger | rider + passenger | rider only |
| Size | slips through 1-block gaps | slips through 1-block gaps | too wide for 1-block gaps |

The enduro and ATV scale the server's config: a server that makes the dirt bike faster makes them faster in the same
proportion. Their own differences live in `attributes.vehicle` of `assets/dirtbike/entities/enduro.json` and `atv.json`.

**Getting one**
- Creative: search "Dirt Bike", "Enduro" or "Sport ATV" (six colors each).
- Survival (3×3 grid). In every recipe the leather (normal) color picks the paint, and plain leather gives red:
  ```
  Dirt Bike         Enduro            Sport ATV
  .  L  .           .  L  .           .  L  .       L = leather    G = temporal gear
  P  G  P           S  G  S           S  G  S       P = iron plate S = steel plate
  P  .  P           C  G  C           S  G  S       C = steel chain
  ```

**Using it**
| Action | Control |
|---|---|
| Place | Right-click a block with the bike item (it faces where you look) |
| Ride | Right-click the vehicle. The front seat drives; on the bikes a second player can hop on the back |
| Throttle / brake, then reverse | W / S |
| Steer | A / D |
| Boost | Sprint key + W (28 → 44 blocks/s, about 100 → 160 km/h) |
| Jump | Tap Space to hop; hold to compress the suspension, release for a big jump (up to about 4.5 blocks). At the lip of a ramp, hold Jump and release it right there for a preload jump |
| In the air | W tilts the nose down, S tilts it up; you keep some steering and a little throttle |
| Get off | Sneak |
| Camera | The camera key still works while riding |
| Pick up | Shift + right-click an empty bike |

**How it rides**
- The terrain is treated as smooth dirt. Block stairs ride like a slope, a single block is a mound, slabs are gentle slopes. The suspension soaks up what is left and bottoms out with a thump on hard landings.
- Momentum climbing. At a crawl anything taller than `StepHeight` (1.25 blocks) is a wall. With speed the vehicle rolls up taller steps: about 2 blocks at 15 blocks/s and up to `MomentumStepHeight` (3 blocks) from `MomentumStepFullSpeed` (24 blocks/s). Each step costs speed, and anything taller stays a wall.
- Hills cost speed, and going downhill gains it. The engine is power-limited, so a climb at speed bleeds speed off and the engine bogs. Good ground climbs a block staircase at about two thirds of top speed. Steep or slippery slopes (snow, ice) need a run-up, and ice cannot be climbed from a standstill.
- The shocks load up at the base of a ramp or dip, more the faster you are (they bottom out at boost speed), and release at a crest or lip. At a sharp lip the rider soaks up part of the lift, unless Jump is held: holding Jump into the lip and releasing it there pops you higher.
- Surfaces differ. Grip, drag and how far the wheels sink depend on the block under each wheel:

  | Surface | Blocks | Effect |
  |---|---|---|
  | Hard | stone, ore, brick, metal, paths, packed dirt | solid grip, low drag |
  | Soil | dirt, grass, forest floor | best grip |
  | Gravel | gravel | a little slower and looser |
  | Sand | sand | slow, wheelspin |
  | Snow | snow blocks and layers | heavy drag, needs a run-up |
  | Ice | ice, glacier ice | almost no grip, you slide, cannot climb |
  | Mud | peat, clay, farmland, muddy gravel | heavy and slow |
  | Wood | planks, logs | good grip, low drag |
  | Foliage | leaves or plants as floor | soft and slow |
  | Water | the bed of a ford (see below) | heavy drag, looser grip |

- Too much throttle on loose ground spins the rear wheel and throws up dirt. In hard corners on sand, snow or ice, or at boost speed, the rear slides out. Slides are limited and always recover.
- Water. You cannot ride on top of lakes. Water up to about 1.1 blocks deep is a ford: you drive along the bed with extra drag (more at speed), less grip and a big spray. At boost speed you can skim across a short stretch of deep water (you need to stay above about 35 blocks/s, and you lose speed fast, so it is a gap, not a lake). In deeper water you are dismounted and swim. The bike sinks to the bed, cannot be mounted there, and can be picked up with shift + right-click. A riderless bike that rolls into deep water sinks too.
- Air. Small bumps keep the bike planted at cruising speed; at high and boost speed rollers give short real air, and ramps always launch. Off a lip the springs pop the bike up, it hangs near the top of the arc (`HangGravityScale`) and drops a little faster than plain gravity, and the long-travel suspension soaks up the landing.
- The camera and rider follow a calmer line than the bike, so you see the bike work under you while the view stays steady.

**Foliage**
What the bike pushes through depends on what it is. `RideThroughLeaves` must be on (off gives vanilla leaf walls again).

| Class | Examples | Effect |
|---|---|---|
| Grass and plants | tall grass, flowers, ferns, mushrooms, vines | tiny drag, a swish at speed, never breaks |
| Leaves | tree leaves | moderate drag per block; grown leaves can break above about 12 blocks/s, more often the faster you go |
| Branchy leaves | branchy leaves | heavy drag, wobble and a jolt; grown ones can break above about 24 blocks/s, and drop sticks |
| Bushes | wild berry bushes | slow you to a crawl (about 6 blocks/s) and only break if `BreakBushes` is on |
| Protected | crops, saplings, planted bushes and fruit trees, placed (player-built) leaves | tiny drag, never break |
| Solid plants | stumps and other solid plants and wood | walls, as before |

Breaking is decided by the server, respects land claims, and is rate limited (about 8 blocks per second per bike). Slow pushing never breaks anything. You get rustle, branch and splash sounds and falling leaf and twig particles; `ObstacleSoundVolume` sets their volume.

**What makes it forgiving**
- No damage, and you are never thrown off.
- Walls: glancing hits scrape you along the wall and turn you to follow it. Head-on hits just stop you, with no bounce.
- Always lands on its wheels. Landing sideways still keeps most of your speed.
- Plows through leaves, branches and bushes (slowed, and some leaves break); tree trunks still block you.
- If the terrain ahead has not loaded yet, the bike brakes to walking pace before the edge instead of falling into it.
- A riderless bike rolls, falls and floats, then goes to sleep until something changes under it.

**Feedback**
- The bike leans into turns, pitches with slopes and jumps, and dips on landings.
- Wheels spin with speed and the handlebars turn with your steering.
- Layered engine sound for each vehicle (a 250 cc four-stroke motocross single, an 890 cc 270° parallel twin, a 450 cc four-stroke single). Each one has idle, on-throttle and off-throttle loops recorded at several rpm, a real sequential gearbox (revs out, cuts power and drops on each upshift, blips on downshifts), the rev limiter bouncing in the air, an electric start (the starter motor labouring on each compression, the catch, settling to idle), the engine dying when you get off, gear-change clunks, afterfire pops when you shut the throttle, and Doppler on bikes that pass you. The engines (exhaust and intake) and their afterfire pops are rendered with Engine Simulator, a physical engine simulation (`tools/esim_engine.py`); the gear change and starter motor are synthesised. You can listen to example laps in `docs/sound-previews/`.
- Dust trail (roost on loose ground), water spray, exhaust puffs and landing thumps, with camera shake on big landings.
- Chase camera and a km/h speedometer.

**Camera**
- Mounting as the driver switches you to third person with a chase camera, and getting off restores your previous view. The camera key still works while riding.
- The camera swings behind you with a lag in turns, widens the field of view with speed, dips on landings, and stays above the ground: it rises over hills behind you and moves in when solid ground, rock or a trunk is in the way. Leaves, branches, bushes and plants between you and the camera are cut away instead (`CameraSeeThrough`), so forests don't push the camera onto your head.
- Move the mouse to look around the bike; it swings back behind after about 1.5 seconds without mouse movement.
- Set `ForceThirdPerson` to `false` to keep your own view, or `ChaseCamera` to `false` for the vanilla camera.

**Known limitations**
- At speed the wheels can sit up to about half a block inside a block edge (more on steep side slopes at a crawl).
- After a hard landing at boost speed, the camera line can float above the bike for a moment.
- Crawling over single steps is bumpy by design.
- Boosting over rough ground bottoms out the suspension often, by design.
- Steep faces from a standstill are marginal; you may wheelie.
- Skimming over deep water needs boost speed.
- Other players' bikes are drawn from an estimate based on network data, so they can look slightly different from what the driver sees, and other players do not see your water or skim state in the pose.

## Config

Two files, both in `VintagestoryData/ModConfig/`:

- `dirtbike.json` (server, or single player) is created on first start and holds everything. The server sends it
  to every client, so multiplayer uses the server's physics numbers. If the file cannot be parsed, the mod keeps
  it untouched, saves a copy as `dirtbike.json.bak`, logs an error and runs on the defaults until you fix it.
- `dirtbike-client.json` (each player's own client) holds only the presentation keys: `ChaseCamera`,
  `ForceThirdPerson`, `CameraDistance`, `CameraHeight`, `SpeedFov`, `CameraLag`, `CameraFreeLookReturn`,
  `CameraCollision`, `CameraSeeThrough`, `CameraSeeThroughRadius`, `EngineVolume`, `ObstacleSoundVolume`,
  `Particles`, `CameraShake`, `ShowSpeedometer`, `MaxLeanDegrees`. On that client these override the server's
  values for the same keys. It is created on first join: in single player it is seeded from your `dirtbike.json`
  (so camera settings you already tuned carry over), otherwise from the values the server sends. Edit it, restart
  the game; a malformed file is ignored (and left alone) for that session. After the file exists, changing those
  keys in `dirtbike.json` no longer affects that client.
 Speeds are in blocks per second; accelerations are in
blocks per second squared. Files from older versions are upgraded automatically: values you never touched get the
new defaults and values you changed are kept (`ConfigVersion` tracks this, it is currently 8; leave it alone).
Out-of-range values are clamped when the physics reads them, so a typo cannot break the bike. Client and server must run the same mod version.

**Just want a fast vehicle?** Set `TerrainEffect` to `0` and every block rides like stone; values in between turn
the material differences down. Setting `SlopeGravityFactor` to `0` makes hills not matter either.

| Setting | Default | What it does |
|---|---|---|
| `MaxSpeed` / `BoostMaxSpeed` | 28 / 44 | Top speed normally and while boosting (limited to 80 / 120) |
| `Acceleration` / `BoostAcceleration` | 17 / 26 | How quickly it gets up to speed |
| `BrakeDeceleration` | 34 | Braking strength |
| `ReverseMaxSpeed` / `ReverseAcceleration` | 5 / 8 | Reverse speed and acceleration |
| `CoastDeceleration` / `CoastDrag` | 1.5 / 0.25 | Slowing down with no throttle (constant and speed-proportional) |
| `TurnRateLowSpeed` / `TurnRateHighSpeed` | 2.6 / 1.2 | Turn rate in rad/s; the bike gets more stable at speed |
| `SteerResponsiveness` | 7 | How fast steering input is applied |
| `AirTurnFactor` / `AirControl` | 0.8 / 1.6 | Steering and velocity turning in the air |
| `StepHeight` | 1.25 | Tallest step climbed at a crawl (clamped 0.3 to 2.2) |
| `MomentumStepHeight` / `MomentumStepFullSpeed` | 3 / 24 | Tallest step climbed with momentum, and the speed at which it is reached (clamped 0.3 to 3.3 / 2 to 120); set `MomentumStepHeight` equal to `StepHeight` to turn momentum climbing off |
| `Gravity` / `MaxFallSpeed` | 22 / 60 | Lower gravity for floatier jumps |
| `SlopeGravityFactor` | 0.9 | Share of real gravity felt along slopes (1 = physical, 0 = hills do not matter) |
| `TerrainEffect` | 1.0 | 0 to 1: how much surface materials matter (0 = everything rides like stone) |
| `RideSmoothness` | 30 | Vertical acceleration (blocks/s²) the terrain may ask of the bike: lower glides more, higher follows bumps more |
| `LateralGripBoost` | 1.5 | Cornering grip over straight-line grip (higher = less sliding) |
| `SuspensionTravel` | 0.45 | Suspension travel in blocks (clamped 0.12 to 1) |
| `GroundAdhesion` | 3 | Extra gravity just above the ground after a small unintended takeoff, which keeps the bike on the dirt; it fades out at high speed and for real launches; 1 = off |
| `HangGravityScale` | 0.55 | Gravity near the top of a jump (1 = plain ballistic arc, lower = more hang time; clamped 0.2 to 1) |
| `LipSoak` | 0.15 | Share of a big ramp launch the rider soaks up (small kicks are soaked more, so bumps stay planted) |
| `JumpMinVelocity` / `JumpMaxVelocity` / `JumpChargeTime` | 7.5 / 14 / 0.6 | Tap-hop strength, fully charged jump strength, seconds to full charge |
| `RampLaunchThreshold` | 4.5 | Vertical speed at takeoff above which you get real air instead of being kept on the ground |
| `MaxRampLaunchVelocity` | 20 | Launches faster than this are pulled down towards it |
| `AirThrottleSpeed` / `AirThrottleAcceleration` | 6 / 7 | Throttle available in the air |
| `LandingSpeedRetention` | 0.96 | Share of speed kept on landing |
| `WallSlideFriction` / `WallDeflectRate` | 5 / 9 | How walls scrape and turn you |
| `WaterSpeedFactor` | 0.85 | Scales water handling |
| `RideThroughLeaves` / `FoliageDrag` | true / 0.6 | Pass through leaves and bushes (false = leaf walls as in vanilla), and the overall scale of foliage resistance |
| `ObstacleBreaking` / `BreakBushes` | true / false | A fast bike breaks grown leaves and branchy leaves (claims respected); bushes only break with `BreakBushes` |
| `MaxLeanDegrees` | 38 | Maximum lean in turns |
| `ChaseCamera` | true | Chase camera while riding (false = vanilla camera) |
| `ChaseCameraStrength` | 2.2 | Legacy alias from before 2.1: only used if you changed it and left `CameraLag` alone (`CameraLag` = strength x 6 / 2.2) |
| `ForceThirdPerson` | true | Switch to third person when you start driving; restored when you get off |
| `CameraCollision` | terrain | What the riding camera collides with: `terrain` passes through leaves, branches, bushes and plants but pulls in for ground, rock and trunks (so it never shows tunnels under the ground), `none` passes through everything, `full` is vanilla |
| `CameraSeeThrough` | true | Riding camera (third person): foliage between the camera and the bike (leaves, branches, bushes, grass) is cut away, solid blocks never (a dithered hole in the terrain drawing only; shadows, water and other entities are untouched) |
| `CameraSeeThroughRadius` | 2.0 | Radius of that hole around the bike, in blocks (0.6 to 3) |
| `CameraDistance` / `CameraHeight` | 5.0 / 3.0 | Distance behind the bike and eye height above the ground under it, in blocks |
| `SpeedFov` | 10 | Degrees of field of view added at boost top speed (0 = off) |
| `CameraLag` | 6 | How tightly the camera follows the bike's heading (higher = less swing in turns) |
| `CameraFreeLookReturn` | 1.5 | Seconds without mouse movement before free look returns behind the bike |
| `EngineVolume` / `ObstacleSoundVolume` | 0.55 / 1 | Engine volume (loops, start / stop, shifts, pops), and rustle, branch and splash volume (0 = silent) |
| `Particles`, `CameraShake`, `ShowSpeedometer` | true | Presentation settings |

Removed in 2.2.1 (unused; old files that still contain `SnapDownDistance`, `RampLaunchFactor` or `AllowWaterRiding` load fine and lose them on the next save).

Further internal tunables (suspension, tyre model, surface filter, rider line) live in
`sim/DirtBike.Sim/SimTuning.cs`; they are not in the config file.

## Building

Requirements: .NET 10 SDK and Vintage Story 1.22. The build looks for the game in `G:\Games\Vintagestory`;
set the `VINTAGE_STORY` environment variable to point it somewhere else.

```
dotnet build -c Release
```

This produces `bin/Release/dirtbike_0.303.0-pre.13.zip` (the version comes from `modinfo.json`; older zips in that folder are deleted). Drop it into `%APPDATA%/VintagestoryData/Mods`.

Generated assets can be rebuilt with Python (needs `numpy`, `scipy`, `Pillow`, `soundfile`):

```
python tools/gen_shape.py      # model + animations -> assets/dirtbike/shapes/entity/dirtbike.json
python tools/gen_textures.py   # 16x16 textures     -> assets/dirtbike/textures/entity/dirtbike/
python tools/gen_sounds.py     # synthesised engine sounds -> assets/dirtbike/sounds/engine/<vehicle>/
python tools/sample_engine.py --build atv   # the ATV's engine from real recordings (downloads them to tools/recordings/)
python tools/gen_sounds.py --preview ride.csv ride.ogg # mix a ride from SimHarness --engine-trace (one fixed gain for all)
python tools/gen_sounds.py --analyze   # per loop: level, crest, band energy, 80 Hz high-pass loss, 50 ms level spread, cycle correlation
python tools/gen_sounds.py --measure rec.wav [--rpm 6000 --stroke 4]   # the same numbers for any recording, e.g. a real engine
```

## How it works (for tinkering)

The ride model is plain C# with no game types, in `sim/DirtBike.Sim/` (`BikeSim.cs`, `Surface.cs`, `SimTuning.cs`,
`Terrain.cs`). It is compiled into the mod (see `DirtBike.csproj`) and into the offline test harness. The game side
is a thin layer around it. The longer design write-ups are in `docs/ride-physics-design.md` and `docs/v2.1-design.md`.

- **Ground.** `Surface` turns block columns into a smooth "dirt" height field (a staircase becomes a slope, walls and
  tall steps contribute nothing, drops are capped), then filters it along the travel line with a "big wheel" whose
  radius grows with speed. `RideSmoothness` sets how much the ground may push the bike. `src/VoxelTerrain.cs` adapts
  the game's blocks to this (one scan per block column per tick, cached), and `src/SurfaceMaterials.cs` maps blocks to
  surface kinds (grip, drag, sink); `TerrainEffect` blends those towards plain stone.
- **Bike.** `BikeSim` runs at a fixed 60 Hz (substepped): a chassis on two spring/damper wheels, engine, brake,
  traction limits, slope gravity, a capped tyre side force (drifting), ballistic air with air control, and walls
  that only remove the velocity component into them. A "rider line" with bounded acceleration and jerk is what the
  seat and camera follow.
- **Who simulates.** `src/EntityBehaviorDirtBikePhysics.cs` is the host. While someone rides, the rider's client
  runs the sim from the game's mount physics tick and sends the position to the server; while nobody rides, the
  server runs it (and puts a resting bike to sleep). It publishes the wheel line, heading, pitch, lean and velocity
  to `entity.Pos`; pitch and lean travel with the game's position packets.
- **Drawing.** Nothing integrates springs per frame. `src/EntityDirtBike.cs` owns one `BikePose` (`src/BikePose.cs`)
  that the renderer, the seat and the camera all read, interpolated between the last two sim ticks with the game's
  own camera interpolation, so bike, rider and view agree at any frame rate. `src/BikeRenderClock.cs` marks where
  in the frame code is running so that every read gets the right snapshot. `src/DirtBikeRenderer.cs` draws the bike
  and handles sound, particles and the chase camera; `src/DirtBikeSeat.cs` places riders.
- **Other players' bikes.** No sim runs for them on your client. `src/RemotePoseEstimator.cs` builds their pose
  each frame from the interpolated position stream and the networked pitch and lean, using only unconditionally
  stable filters.
- **Suspension and hills.** `Surface` keeps hill-scale geometry (ramp feet, crests) and removes only block quantisation, so the shocks load with speed squared. Sharp lips launch: small kicks are soaked up (`SmallLipSoak` 0.6), big ones only by `LipSoak` (0.15), the compressed springs add `LipPop`, and Jump held into the lip skips the soak. In the air `HangGravityScale` lowers gravity near the apex; `GroundAdhesion` only catches small skips at cruising speed.
- **Momentum steps.** `BikeSim.UpdateStepHeight` raises the step height the `Surface` treats as rideable from `StepHeight` to `MomentumStepHeight` with ground speed (held in the air, so a jump does not change it), capped below the terrain adapter's upward reach (`Reach.Up`, 3.6 blocks).
- **Vehicle types.** `src/VehicleProfile.cs` reads `attributes.vehicle` from the entity type: `scale` multiplies `SimTuning` fields after the config is applied, `set` replaces them (wheelbase, footprint, `LeanFactor`, `CrossSlopeTilt`, `MinGrip`), plus the drawn wheel radius, exhaust position and the `engine` sound block (see below). Item code = entity code. `tools/gen_shape.py` builds all three models and `tools/gen_sounds.py` all engine sounds. The engine force is limited by power over speed.
- **Water.** `BikeSim` fords water up to `ShallowDepth` (1.1) with `FordDrag`, planes above `SkimMinSpeed` (35) losing `SkimDeceleration` (25), and otherwise sinks. `EntityBehaviorDirtBikePhysics` (`DeepWaterWatch`) asks for a dismount after about 0.3 s in deep water, and `DirtBikeSeat.CanMount` refuses mounting there.
- **Rendered engines.** `tools/esim_engine.py` makes every vehicle's loops with Engine Simulator (AngeTheGreat's open-source engine-sim, MIT). It simulates the engine itself (crank, piston, valves, combustion, the gas in the intake and exhaust) and makes the sound from the exhaust flow. `tools/esim/setup.sh` builds a small windowless renderer, `esrender`, from a pinned engine-sim checkout (small patches in `tools/esim/patches`: std::filesystem in place of Boost, a hook that captures the synthesizer before its auto-leveler, and cycle-to-cycle combustion variation, `esrender --cycle-var`; esrender also writes the simulated intake inflow and plenum pressure, and every valve's lift). Each engine is a script in `tools/esim/engines`: `atv450.mr`, a 95 × 63.4 mm 450 cc single with a light flywheel, a big cam and a free-flowing pipe; `mx250.mr`, the dirt bike's 250 cc four-stroke motocross single (72 × 61 mm: engine-sim's flame cannot keep up in a real 250F's very short stroke at high revs, so the stroke is longer and the spark advance large); `twin890.mr`, the enduro's 890 cc parallel twin with its crankpins 90° apart, firing 270° then 450° apart into one silencer. All three use engine-sim's exhaust impulse response `minimal_muffling_02`, picked by ear from six. The idle, redline, stroke and layer rpm come from the entity json. Each layer is rendered on a simulated dyno that holds the crank at the layer's rpm, on full throttle (on-load) or with the throttle shut (overrun); the idle is the dyno holding idle rpm at the idle stop, which needs almost no torque. Because the crank angle is known at every sample, each loop is a whole number of cycles (about 4 s; idle 6 s) starting at the same crank angle, and its wrap crossfades into the cycle that really came next. Engine-sim's own combustion randomness fades out once the charge is turbulent, so above idle every cycle burned identically (successive cycles 98–99 % alike); `cycle_var` gives each combustion its own burning efficiency and flame speed (a Gaussian spread per vehicle, bounded at 2.5σ; the two share a common "combustion quality" (correlation 0.3) and a fifth of each cylinder's last draw carries into its next cycle; set for a 1.3–2 dB cycle-energy spread on load; the idle gets 30–40 % of it, loops below 2600 rpm 80 % on the ATV and the dirt bike). The intake sound is the rate of change of the simulated air flowing in from the atmosphere (a small opening radiates as a monopole) through a resonant airbox band per vehicle, with a smaller second resonance (`intake`), cut at the same samples as the exhaust and mixed under it: at most 12–16 dB under the exhaust on full throttle, less at low revs, and nearly silent on the overrun, where the closed throttle chokes the flow; near the redline, where the engine breathes less, the intake is lifted by at most `intake.top_db`. The mechanical sound comes from the simulated valves and crank, which engine-sim moves but does not sound: each valve meeting its seat (at the cam's closing velocity where the lift crosses the valve lash) and being picked up again strikes a few decaying head modes; the springs and followers add a noise that follows the valve's acceleration; piston slap at each firing TDC (found from the valve overlap), primary-gear mesh and bearing rumble make the rest (`mech`). Being load-independent it is set against the on-load sound at the same rpm (valvetrain 20–23 dB under it at idle, 24–28 dB at the redline; the rest 27–30 dB), so it comes through more on the overrun and at idle. The start adds a synthesised starter motor driven by the simulated cranking speed (commutator whine, pinion mesh and brushes, labouring on each compression, a solenoid clunk), 9 dB under idle; 30 ms after the catch its overrunning clutch lets go, the solenoid clicks out and the motor spins down on its own. There are three starts (`starts`), each its own combustion draw, the third cranking with less throttle and catching later, like a cold engine. The limiter is a free rev into the rev limiter (the dirt bike has too little power to spare at its redline to bounce off it, so it is rendered cutting at `limiter_rev` and pitched up to the redline). Start is the starter catching with the throttle cracked, the dyno then easing the revs down to idle by 1.8 s (`startTime`), with the catch flare held to 8 dB over idle; stop is the ignition cut at idle. Pops are afterfire pressure spikes convolved with the same exhaust impulse response: four kinds, four variants of each (`pops: 16`). All the layers then get one EQ that gives the ATV's layers the long-term spectrum of the real quad recording at the same revs (third-octave, ±12 dB); the dirt bike and enduro reuse that curve (same synthesizer, same exhaust response), so build the ATV first, and add their own `post_eq` (leaner lows, more upper-mid rasp: a race single and a big twin are not a quad); the dirt bike's overrun gets `off_eq` on top (it was two to three times brighter than on-load; more below 4000 rpm, less above 8000). Each loop's share of 320–650 Hz and above 1 kHz is then pulled onto the trend over the revs, so a loop whose harmonics happen to land on a pipe resonance does not stand out. Loudness follows `levels` (on-load −10 → 0 dB through the revs, overrun 10 dB under on-load at the bottom of the revs and 7–8 dB at the top, idle −17 dB, plus a per-vehicle gain). Loops of one engine share strongly periodic harmonics, so two neighbours can partly cancel in an equal-power crossfade (correlation down to −0.6: a 4 dB dip). The build measures each pair's correlation as the game plays them (averaged over eight relative loop positions, since loops of different lengths drift against each other by whole cycles) and their RMS ratio, and the same between each on-load loop and the overrun loop nearest it for the throttle crossfade, and writes them to the entity json (`xfadeOn`, `xfadeOff`, `xfadeLoad` and their `...Ratio`s); the mixer divides the excess or missing power out, by at most 3 dB. Renders are cached in `tools/esim/.work`; `--demo` renders one ride gesture through several exhaust impulse responses for listening.
- **Recorded engine.** `tools/sample_engine.py` (the ATV's sound up to 0.303.0-pre.7) builds the same set of loops from real recordings. It tracks the firing rate through a recording (a harmonic sieve, with the octave settled by how the combustion envelope repeats), finds every combustion near where that rate predicts it, and sorts the cycles into idle, on-throttle (revs rising) and overrun (revs falling, once the exhaust has quietened after the throttle shut); the top of each rev counts as on-throttle. It then takes whole runs of up to 12 consecutive real cycles near the target rpm and time-warps each run as one piece so its combustions land on the target spacing, around a circle of *m* cycles; runs crossfade in the quiet before a combustion, so the loop has no seam; the next run is preferably one that joins well (similar waveform before its combustion, similar loudness). Within a run the exhaust's ringing carries on from cycle to cycle as recorded. An on-load loop below the recorded on-load revs is made from the idle recording, warped up. The idle is a stretch of the idle recording itself, looped where its waveform repeats. Loop loudness follows a set curve (`levels`): on-load rises through the revs and overrun sits 8 dB below it. The recorded quad only revs to about 4500 rpm, so the ATV *sounds* from idle to `soundRedline` (5500) while its engine runs to 8000: every loop is made at its sound rpm (the top ones warped up from the highest recorded revs), and all layers share the mapping, so they stay in step. Start and stop are cut straight from the recording; the gear change and pops stay synthesised. `SOURCES` in the script lists every recording with its licence. `--replay` plays a stretch of a recording's rpm and throttle through the game's mix, for A/B checks against the recording.
- **Synthesised engine.** `tools/gen_sounds.py` synthesised each engine from a physical model up to 0.303.0-pre.3; it still makes the gear change and the pops (for engines marked `recorded`, only those). Every firing sends a blowdown pressure pulse down the exhaust; its pressure, width, front steepness and turbulent rasp vary from cycle to cycle and grow with load. The exhaust is a multi-section waveguide (Kelly-Lochbaum scattering between tube sections: the two-stroke's diffuser, belly, baffle cone and stinger, a separate header per cylinder on the twin), then saturation that grows with load, muffler resonances and tailpipe radiation. While the firing rate is below about 80 Hz the low pressure swing is clipped and rectified into its 90–450 Hz harmonics, so the idle keeps its body on small speakers. Under high load the hard blowdown front also leaks through the shell as a 0.9–3 kHz bark. On top of that come intake pulses and air rush through the airbox, engine-block modes struck by each combustion, valve ticks, a crank-locked mechanical clatter that fills the gaps between a single's idle thumps, and primary-gear whine. The twin's cylinders differ slightly in front steepness, turbulence and valve noise. Cycle-to-cycle variation gives the lumpy idle and the two-stroke "ring-ding" on the overrun. Each vehicle has its own rev limiter (`limiter` in `ENGINES`): the two-stroke signs out with irregular misfires, the twin has a quick, shallow fuel cut, the thumper a slow, deep ignition cut. Pops are four different afterfire events (a crack, a dull thud further down the pipe, a crackle near the end, a double bang), each sent through the exhaust from where it lights off. Loudness is set per loop (`level` in `ENGINES`): on-load rises through the revs, most of it where the engine comes on the pipe, overrun and idle sit at fixed offsets. The gear change is a muted thunk: a soft 3 ms strike on the gearbox's low modes, low-passed at 2.5 kHz, peaking at -14 dBFS and played at about a third of the engine's volume. Loops are exactly periodic: every random draw repeats every *m* cycles, so there is no crossfaded seam. Every loop starts at the same crank angle, and a loop that starts late is seeked to the crank phase of the ones playing, so crossfaded layers stay in step instead of comb-filtering. The `engine` block in the entity json (`sounds`, `idle`, `redline`, `stroke`, `on`, `off`, `gears`, `shiftTime`, `popRate`, `pops`, `startTime`, and `soundRedline` for recorded engines that rev lower than the game's, `crossfade` for how much of each rpm interval two loops overlap: different recordings played together beat, so the recorded ATV used 0.25; the rendered one uses 0.3; `xfadeOn` / `xfadeOff` / `xfadeLoad` and their ratios, written by the build; `starts`) lists the rpm each loop was made at. `sim/DirtBike.Sim/EngineAudio.cs` is the engine-free model of rpm, gearbox, clutch, free revving in the air and the mix: an equal-power crossfade between the two nearest loops, each pitched by rpm / its own rpm (never more than about ×1.4), with on-throttle against overrun crossfaded by load. Load is not throttle: it dips to under half while a gear change cuts the torque, and drops while the wheel spins free in the air; it follows an opening throttle in about 80 ms and a closing one in about 200 ms. After a gear change the revs slide to the new gear over about 0.2 s; flat out it shifts at 97 % of the redline. Wheelspin raises the revs through a smoothed slip, so a tyre scrabbling up a block step does not flare them. Afterfire is armed by sustained wide-open throttle and set off by shutting it (not in the first 80 ms, and never on a gear change); feathering a cruise does not pop. Sharp cracks are likelier at high revs, dull thuds at low revs, the multi-bang kinds rare. `src/EngineSound.cs` plays it, stops silent layers, and adds the one-shots and Doppler. Recorded engine loops can replace the synthesised ones: drop files with the same names in and list their rpm.
- **Foliage.** `src/ObstacleClassifier.cs` classes every block once per id; `src/ObstacleField.cs` turns the swept volume into the sim's `ObstacleResistance`, `ObstacleSpeedCap` and `ObstacleWobble` hooks; `src/ObstacleBreaker.cs` is the server side that breaks blocks; `src/ObstacleEffects.cs` plays sounds and particles.
- **Camera.** `src/BikeChaseCamera.cs` applies the camera to the game and `src/ChaseCameraCore.cs` is the game-free camera maths (lag, FOV, free look, collision pull-in). Both read the same latched bike pose as the renderer.
- **See-through.** `src/OcclusionCutaway.cs` hooks the chunk shader load (`chunkopaque`, `chunktopsoil`, `chunktransparent`) and adds a discard in a cone from the eye to the bike (`src/CutawayShader.cs` holds the GLSL, `src/CutawayMath.cs` the game-free geometry); uniforms are set when those programs are bound.
- `src/DirtBikeConfig.cs` holds the config, its migration and the mapping onto `SimTuning`.

The model faces −X in shape space (Vintage Story's convention for entity forward). The bike's left is +Z.

### Testing

`sim/SimHarness/` is an offline console program (not part of the mod) that runs the ride model on synthetic block
terrain (flat, staircases, hills, washboard, walls, cliffs, material strips) and on two pieces of recorded real
terrain (`sim/SimHarness/terrain/`). It prints a table of checks: finite state, wheel depth, vibration and
acceleration limits, hill climbing per surface, suspension loading on ramps, walls, jumps, water, frame-rate independence, long runs, determinism.

```
dotnet run -c Release --project sim/SimHarness                 # all checks, exit code 1 on any failure
dotnet run -c Release --project sim/SimHarness -- --quick      # same, long run shortened to 4 minutes
dotnet run -c Release --project sim/SimHarness -- --real       # recorded-terrain routes at 28 and 44 blocks/s
dotnet run -c Release --project sim/SimHarness -- --feel       # suspension, ramp and hill feel report
dotnet run -c Release --project sim/SimHarness -- --camera     # chase camera checks
dotnet run -c Release --project sim/SimHarness -- --vehicles   # dirt bike / enduro / ATV side by side (speed, air, steps, turns, slopes, a real route)
dotnet run -c Release --project sim/SimHarness -- --quick --vehicle atv   # any mode with a vehicle's profile from its entity json
dotnet run -c Release --project sim/SimHarness -- --engine-trace lap.csv --vehicle enduro   # engine rpm / gear / layer mix over a scripted lap
dotnet run -c Release --project sim/SimHarness -- --engine-trace ride.csv --scenario uphill   # or: idle, fullthrottle, gentle, cruise, blips, uphill, airborne, downshift
dotnet run -c Release --project sim/SimHarness -- --trace <terrain>@<speed> --out ride.csv   # per-tick CSV
```

`--help` lists the other modes (`--profile`, `--bench`, `--set Tunable=value`).

Current status (dirt bike): 68 of the 70 checks pass. The two failures are the steep hillside route at 28 and 44 (a wheel sinks up to about 1.2 blocks into a step face while crawling or rolling back on the steepest slope; this predates 0.302). The timing check X11 can also fail when other heavy processes share the machine (median about 180 µs per tick). S1 checks the engine sound of all three vehicles: every file exists, the top gear is reached, the mix keeps constant power and no loop is pitched far from its own rpm, and every scripted ride finishes with a constant-power mix. With `--vehicle enduro` or `--vehicle atv` the suite also reports the dirt-bike calibration targets (top speed 28, jump 4.5 blocks, ramp air windows, cornering slip) as failures, as expected for a different vehicle.

## Credits

- Engine sounds: rendered with [Engine Simulator](https://github.com/ange-yaghi/engine-sim) by AngeTheGreat (Ange Yaghi), MIT licence, including its exhaust impulse responses; tone-matched to "Quad - Accelerations" by Joseph Sardin, [BigSoundBank.com](https://bigsoundbank.com) (CC0). Earlier ATV versions were built from that recording and "Quad - stopped" (CC0).

## Changelog

- **0.303.0-pre.13**: engine sound, after an external review of pre.12. Each engine now has a mechanical layer: valves seating and lifting, valve springs, piston slap, gear mesh and bearings, driven by the simulated valve lift and crank, quiet under the exhaust and most audible at idle and on the overrun. Rolling on and off the throttle no longer dips or bulges where the on-throttle and overrun sounds partly cancel, and the rpm crossfade correction now allows for the two loops' loudness and how they drift against each other. Three start variants, one a slower cold-style catch; the starter lets go after the catch and spins down on its own. Sixteen afterfire pops per vehicle (four of each kind), with the intended odds. Combustion variation is a little more organic (efficiency and flame speed partly linked, and a little carried from cycle to cycle). The dirt bike's overrun EQ depends on the revs, and its slowest loops are a little steadier. Each intake has a second airbox resonance and keeps more presence near the redline.
- **0.303.0-pre.12**: engine sound, after an external review of pre.11. Each engine now has an intake: the simulated air rushing in, through an airbox, mixed under the exhaust (strongest at high revs on full throttle, quiet on the overrun). Starts have a starter motor you can hear. Crossfades between rpm loops no longer dip where two loops partly cancel (up to 4 dB before), and the ATV has an extra overrun loop at 7500 rpm. The dirt bike's combustion, and the ATV's at low revs, is a little steadier (they had the odd very weak cycle) and its overrun less buzzy. Afterfire kind follows the revs. The engine scripts' redline, gears and default exhaust now match the game.
- **0.303.0-pre.11**: engine sound, after an external review of pre.10. The dirt bike and enduro now really start: their engines did not catch, so the start sound was a starter fading out; all three catch and settle to idle in 1.8 s. Combustion varies from cycle to cycle (successive cycles were 98–99 % alike; now 82–94 %), and loops are twice as long. The dirt bike's limiter now cuts and bounces like an ignition cut. The dirt bike and enduro have their own EQ on top of the quad's: leaner lows, more upper-mid rasp. The ATV's 8000 rpm loop no longer jumps out in brightness as much. Overrun keeps more presence at high revs (7–8 dB under on-load, was 10). Pops go through each vehicle's own exhaust response, 4 dB quieter, never on gear changes, and the dirt bike pops more often. Gear changes keep a little more power and the thunk is quieter. The dirt bike is 1.5 dB louder, the enduro 0.5 dB.
- **0.303.0-pre.10**: the dirt bike and enduro are rendered with Engine Simulator too. The dirt bike is now a 250 cc four-stroke motocross single (idle 1900, redline 12,000); the enduro an 890 cc 270° parallel twin. The ATV revs to 10,000 (was 8,000). Gear changes are subdued: a quieter, duller thunk, a smaller power dip and the revs sliding to the next gear instead of snapping; flat out the gearbox shifts at 97 % of the redline (was 93 %). The dirt bike's pops are a thumper's.
- **0.303.0-pre.9**: the ATV's rendered engine uses a different exhaust (engine-sim's `minimal_muffling_02`, picked by ear), still tone-matched to the real quad.
- **0.303.0-pre.8**: the ATV's engine is now rendered with Engine Simulator instead of cut from recordings: a simulated 450 cc single, held on a dyno at each layer's exact rpm, on full throttle and shut. It has real loaded and high-rpm sound all the way to the 8000 rpm redline (no more `soundRedline`), every loop is whole cycles from the same crank angle, and its tone is matched to the real quad recording. Crossfade 0.3. New `tools/esim_engine.py` and `tools/esim/`.
- **0.303.0-pre.7**: the ATV's neighbouring loops now crossfade over only the middle quarter of each rpm interval (new `crossfade` engine setting), so two different recordings beating against each other is brief; its loops pick runs that join smoothly.
- **0.303.0-pre.6**: the ATV's recorded loops keep whole runs of recorded waveform (time-warped as one piece) instead of single cycles, which keeps the recording's harmonic balance; the top of each rev now counts as on-throttle; the lowest on-load loop comes from the idle recording; the sound redline is 5500 rpm.
- **0.303.0-pre.5**: the ATV's recorded engine, rebuilt after an A/B check against the recording. The rpm tracker had read many free revs at half their speed; it now follows the firing rate. Loops are made from runs of consecutive recorded cycles instead of single cycles in random order, the idle is the recording itself, and the overrun is 8 dB quieter than on-load. The sound runs from idle to 4600 rpm (new `soundRedline` in the engine block) while the engine still revs to 8000.
- **0.303.0-pre.4**: the ATV's engine is built from real recordings instead of synthesised. Its idle, on-throttle, overrun and limiter loops are made from a real quad's own combustions, and its start and stop are the recording's. Its sound rpm range follows the recording: idle 1450, redline 8000; its gearing and speeds are unchanged. New `tools/sample_engine.py`. The dirt bike and enduro are still synthesised.

- **0.303.0-pre.3**: engine sound, third pass (after a second listening review), with fewer changes this time:
  - **Loudness:** on-load loops now get louder through the revs. The dirt bike rises 7 dB, 4 of them as it comes on the pipe between 6,800 and 8,800 rpm; the enduro and ATV rise 5 dB. Version 2 rose only 1.1 dB.
  - **Gear changes:** the clunk peaks at -9 dBFS (it was up to -2). In the mix it now peaks at about the engine's own level.
  - **Small speakers:** the idle has 32–38% of its energy below 80 Hz (it was 55–61%), and an 80 Hz high-pass takes away 2.2–2.9 dB (it was 3.5–4.1).
  - **High rpm:** the enduro at 7,300 rpm has 50% of its energy at 250–800 Hz (it was 63%) and is less repetitive (cycle correlation 0.85, was 0.93). The ATV at 10,200 rpm has 41% at 250–800 Hz (it was 69%). Both gained a 0.9–3 kHz bark under load.
  - **Enduro cylinders:** the two now differ slightly.
  - **ATV idle:** a crank-locked mechanical clatter fills the gaps between thumps. The 50 ms level spread is 11 dB (it was 17).
  - **Pops:** four distinct kinds. Their first 30 ms correlate at most 40% (it was 93–98%).
  - **Rev limiters:** each vehicle has its own.
  - **Runtime:** smoothed wheel slip, so block steps no longer flare the revs (ATV climb rpm wobble ±1,046 → ±274). Afterfire needs sustained full throttle, so feathering no longer pops (ATV cruise 22 pops → 0).
  - **Tools:** new `--scenario` rides for `--engine-trace`, `--measure` for any recording, and fixed-gain previews.
- **0.303.0-pre.2**: engine sound, second pass (after an external listening review). Combustion now varies from cycle to cycle and with load (high-rpm cycle-to-cycle correlation 0.95–0.98 → 0.77–0.93), so it no longer sounds like a held tone. The exhaust is a multi-section waveguide: the two-stroke gets an expansion chamber, and the twin a header per cylinder. The four-strokes have more upper-mid texture: the enduro's 80–250 Hz share fell from 81–85% to 20–56%. There are more, narrower loops (7 on-throttle and 5 overrun bands, each pitched at most ×1.35), and every loop starts at the same crank angle. A loop that starts late joins in phase, so crossfades no longer comb-filter. Load is separate from throttle: free revs in the air sound lighter, and each gear change cuts the torque for 70–100 ms. The rev limiter now really cuts and bounces (about 11 Hz) instead of holding a tone. Idle, overrun and limiter loops are about 6 s long, so repeats are less obvious. Each vehicle has its own starter (dirt bike kick; different motor and gearing on the enduro and ATV) and its own, louder shift clunk. Pops go through each vehicle's exhaust. Output peaks are soft-limited, leaving headroom. New `stroke` field in the `engine` block; `tools/gen_sounds.py --analyze`.
- **0.303.0-pre.1**: new engine sound. Each vehicle has its own synthesised engine: the dirt bike a 250 cc two-stroke, the enduro a 270° parallel twin, the ATV a 450 cc thumper. Sound comes from idle, on-throttle and overrun loops recorded at several rpm and crossfaded, instead of one loop pitched from 0.3× to 2.4×. It adds a sequential gearbox with power-cut upshifts and downshift blips, a slipping clutch at launch, free revs and a bouncing rev limiter in the air, kick or electric start, the engine dying on dismount, shift clunks, afterfire pops on the overrun (most on the ATV), and Doppler on passing bikes. Remote riders' throttle is estimated from their speed. Engine sounds now live in `assets/dirtbike/sounds/engine/<vehicle>/` and are configured by an `engine` block in the entity json (`engineLoop`, `engineRev` and `enginePitch` are gone). New harness mode `--engine-trace` and test S1; `tools/gen_sounds.py --preview` renders a lap to audio.
- **0.302.0-pre.1**: two new vehicles, the Enduro (faster, heavier, planted at speed, rider + passenger) and the Sport ATV (no lean, body rolls with side slopes, rear slides in turns, grippier on ice, one seat), crafted from steel plates and two temporal gears each, with their own models and engine sounds. Ride feel: momentum climbing (2 blocks at about 15 blocks/s, 3 blocks from 24 blocks/s), MX-style air (springs pop the bike off lips, hang time near the apex, a slightly faster fall), ground adhesion only for small skips at cruising speed, longer and plusher suspension (`SuspensionTravel` 0.45), `MaxRampLaunchVelocity` 20. New config keys `MomentumStepHeight`, `MomentumStepFullSpeed`, `HangGravityScale`, `LipSoak`; untouched old `SuspensionTravel` and `MaxRampLaunchVelocity` values are upgraded (`ConfigVersion` 8).
- **0.301.0-pre.1**: first public pre-release, renumbered for the ModDB (the 2.x entries below are the development history). Includes everything listed below.
- **2.2.5**: the riding camera checks the spot it is about to view from: if that spot (with room for the edge of the view) is inside solid ground, rock or a trunk, it moves straight towards the rider until it is in the open, so it can no longer show the inside of the ground; it glides back out once there is room. Foliage still never pushes it.
- **2.2.4**: the riding camera can no longer be moved (or pushed by a hill behind) into the ground: when the ground under or beside the camera is too high it tilts up and looks down more steeply instead of sinking in, and free-look stops at that point.
- **2.2.3**: fixed the riding camera suddenly zooming onto the front fender for a moment: its ground check started from the look-at point ahead of the bike, which is inside the hill on climbs; it now starts at the rider and never pulls closer than 2.5 blocks.
- **2.2.2**: the see-through hole only cuts foliage (leaves, branches, bushes, grass, plants: anything the game animates with wind) and is larger (`CameraSeeThroughRadius` 2.0); solid blocks are never cut. The camera collides with solid ground again by default (`CameraCollision` `terrain`), so swinging it down no longer shows tunnels underground; free look can tilt up at most about 11 degrees. Untouched old values in both config files are upgraded.
- **2.2.1**: review fixes. Config: a malformed `dirtbike.json` is no longer overwritten (backup `dirtbike.json.bak`, defaults until fixed); per-player presentation settings in `dirtbike-client.json`; `MaxSpeed` is limited to 80 and `BoostMaxSpeed` to 120; `SnapDownDistance`, `RampLaunchFactor` and `AllowWaterRiding` were unused and are gone (old files still load); volumes are limited to 0..2. Multiplayer: picking a bike up respects land claims; the deep-water dismount request is checked by the server (driver only, real deep water, rate limited); placing a bike checks for free room and says why it refused. Fixes: no splash sound when you mount a bike standing in water; the engine loop of a bike out of view stops when its rider gets off; no speed spike on a remote bike re-entering view; foliage breaking judges speed from the bike's real speed instead of packet timing; the dismount spot prefers solid ground; internal hang guard in the ground cache at extreme speeds, steadier airborne wheelie reference, fewer allocations. Camera: the see-through hole aims from the camera's real position (shake and offsets included); a single error no longer disables see-through until restart; a shader the driver rejects falls back to vanilla without breaking shadows; dismount only restores a camera mode the mod switched itself; the camera distance and zoom keys are no longer capped at 10 blocks while riding.
- **2.2.0**: see-through riding camera: leaves, branches and terrain between the third-person camera and the bike are cut away with a dithered edge (chunk shaders only, the shadow pass is untouched; the ground under and around the bike stays). New `CameraSeeThrough` (default true) and `CameraSeeThroughRadius` (1.3) settings.
- **2.1.3**: the riding camera sees through blocks and keeps its place behind the bike instead of pulling in at branches overhead (vanilla's wall limiter is skipped while riding, which also saves its raycasts). New `CameraCollision` setting: `none` (default), `terrain` (sees through foliage only), `full` (vanilla).
- **2.1.2**: the chase camera no longer leaps back out after something blocks its view: it waits 0.45 s after the last obstruction, then eases out gently from rest; leaving the close-up "rider's eyes" view near walls glides instead of jumping.
- **2.1.1**: chase camera sits higher and further back (`CameraDistance` 5, `CameraHeight` 3) and looks down at a point ahead of the bike instead of over the rider's shoulder; untouched old camera values are upgraded (`ConfigVersion` 6).
- **2.1.0**: suspension loads at ramp bases and dips and releases at lips (preload jump with Jump); power-limited engine, so hills cost speed (`SlopeGravityFactor` 0.9); no riding on lakes (fords, boost-speed skimming, deep water dismounts and sinks the bike); foliage classes with drag, grown leaves and branchy leaves breaking at speed, bushes slowing you to a crawl; third-person chase camera with lag, speed FOV, landing dips and free look; new config keys, `ConfigVersion` 5.
- **2.0.0**: new ride physics, with terrain ridden as smooth dirt on real suspension, slope gravity, tyre slip and surface materials (soil, sand, snow, ice, mud and more).
- **1.1.0**: smoother riding and faster bikes (higher top speeds, acceleration and braking).
