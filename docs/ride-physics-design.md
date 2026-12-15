# Dirt Bike 2.0 — ride physics design

Goal: riding over Vintage Story's blocky terrain should feel like an MX game (MX Bikes / MX vs ATV, arcade
side): jagged block hills behave like soft dirt mounds at the same angle, suspension soaks up what is left,
surfaces differ in traction and sink, hills cost speed and can be too steep or too slippery, and nothing ever
shakes, at any frame rate, for any length of ride.

## 1. Why 1.1.0 shakes (review of the current code)

1. **Unstable render-side springs.** `DirtBikeRenderer.UpdateVisuals` integrates its springs once per *frame*
   with semi-implicit Euler. For a critically damped spring that is only stable while `omega*dt < 0.83`:
   ride height (omega 18) blows up below ~22 fps, pitch (16) below ~19 fps, suspension similar. Riding fast
   into fresh terrain (heavy worldgen mods, chunk meshing) produces exactly those long frames, the springs
   start ringing, the ride-height clamp (±1.4 blocks) turns it into a bounded up/down shake "within blocks",
   and it gets worse the longer and faster you ride. This matches the report.
2. **Violent feed-forward.** The ride-height target is discontinuous (wheel crosses a block edge) and its
   feed-forward velocity is `slope * speed`: on stair terrain at 44 b/s it flips between 0 and ~29 b/s every
   few frames. Even when stable this is harsh.
3. **Interpolation phase drift.** Yaw is interpolated with a private accumulator that only assumes it is in
   step with the engine's physics accumulator. Any difference makes the phase drift slowly: a jitter that
   comes and goes over minutes.
4. **The physics has no terrain shape at all.** It moves an AABB over block collision boxes: steps are
   teleports (hidden cosmetically), there is no slope, no gravity along slopes, no traction, no suspension.
   Everything that should be "feel" is faked in the renderer after the fact. That cannot be tuned into an
   MX game; it has to be replaced.

## 2. Architecture

```
blocks ──► ITerrain (column floors, ceilings, liquid, material)        VS adapter: src/VoxelTerrain.cs
              │
              ▼
        Surface  (smooth "dirt" heightfield + big-wheel filter)  ┐
        BikeSim  (fixed 60 Hz, substepped rigid-ish bike model)  ├─ sim/DirtBike.Sim  (pure C#, no VS types)
        BikeState snapshots Prev2 / Prev / Cur                   ┘
              │
              ▼
   EntityBehaviorDirtBikePhysics (thin: feeds input, publishes entity.Pos, owns snapshots)
   EntityDirtBike.RenderState   (interpolated snapshot for the local rider, estimator for remote bikes)
   DirtBikeSeat / DirtBikeRenderer (draw only; no physics, no unstable integrators)
```

Rules that make shaking impossible by construction:

* **All dynamics run in the fixed 60 Hz tick** (with internal substeps). The renderer never integrates
  anything that feeds the camera. What it shows is an interpolation between tick snapshots.
* **One interpolation phase for everything**, taken from the engine's own player-physics accumulator (the
  one the camera uses), not a private copy. (Research task R decides how to read it.)
* Any remaining per-frame smoothing (remote bikes, cosmetic wheel spin) uses **unconditionally stable**
  integrators: exact exponential / exact critically-damped step, or fixed substeps of ≤ 1/120 s.
* Positions are `double` everywhere; only offsets relative to the bike are `float` (the user's world is at
  x≈511873, z≈263492).

The core lives in `sim/DirtBike.Sim/` and is compiled into both the mod and `sim/SimHarness/` (a console
test program with synthetic voxel terrain). Feel and stability are verified numerically in the harness,
because nobody can watch the game during development.

## 3. Terrain model

### 3.1 Columns (`ITerrain`, see `sim/DirtBike.Sim/Terrain.cs` — frozen contract)
For block column (bx,bz) seen from height refY: walkable floor top, ceiling, wall flag, liquid surface,
`SurfaceProps` (grip, drag, sink, roughness, kind). ReachUp ≈ 2.3, ReachDown ≈ 5.

### 3.2 Smooth surface H(x, z | y)
Quadratic B-spline (C1) over the 3×3 columns around the point, node value = `y + f(floor - y)` where y is
the querying wheel's own current contact height (continuous in time) and

```
f(d) = d                       for -DropCap <= d <= U0        U0 = StepHeight - 0.2   (≈1.05)
f(d) = U0 * (U1 - d)/(U1-U0)   for U0 < d < U1                U1 = 2*U0               (fades out: it is a wall)
f(d) = 0                       for d >= U1, Wall, not Loaded, or headroom < 1.2
f(d) = -DropCap                for d < -DropCap or no floor   DropCap = 4
```

Effect: a 1:1 block staircase is a 45° dirt slope; a single block is a mound; slabs give gentle slopes;
walls and trunks contribute nothing (collision handles them); cliff edges fall away steeply so the bike
simply leaves the ground. Liquid: node = max(floor, liquid surface) when water riding is on.
The gradient of H is available analytically (ground normal, slope along/across the heading).

At walking pace the mound model would leave the bike half inside a stair edge when parked, so below
~4 b/s H is blended towards the true block top under the wheel (footprint max), fully exact at standstill.

### 3.3 Big-wheel filter G (speed-dependent)
`G(p) = max over s in [-S, S] of ( H(p + s*heading) - s²/(2R) )`, R = max(R0, v²/Amax), R0 ≈ 0.4,
Amax ≈ 100 b/s² (configurable "ride smoothness"), S = min(6, sqrt(2·R·U0)), samples every ≤0.5 block.
This is a wheel whose radius grows with speed: it bridges holes, rounds every corner to radius R, never
dips below the real surface, and never lowers the bike ahead of a cliff. It bounds the vertical
acceleration the terrain can ask for to ~Amax regardless of speed. That is what "gliding" is.
Evaluated per wheel (front +0.78, rear -0.72 along the heading).

### 3.4 Walls and ceilings
A column blocks horizontal motion when (floor - wheelY) > StepHeight, it is a Wall, not loaded, or its
headroom is < 1.2. Tested at the nose, tail and both sides of a ~0.5 wide footprint. Response: slide along
(axis-separated retry), bleed speed by the normal component only, turn the heading towards the slide
direction (existing WallSlideFriction / WallDeflectRate), head-on = stop, never bounce back.
Airborne: same test with threshold 0.5 (but if floor - y <= StepHeight and VelY < 2 it is a mantle: allowed,
the suspension lifts the bike onto it). Ceiling: chassis top (y+1.3) clamps under CeilingY.
Unloaded terrain keeps the existing look-ahead braking.

## 4. Bike model (BikeSim)

State (doubles for position): x, y, z; horizontal velocity (vx, vz); vy; yaw; pitch θ and rate; lean φ and
rate; steer; throttle; jump charge; per-wheel compression and contact flags; blended SurfaceProps.
`y` is the height of the wheel-bottom line under the bike centre with the suspension at rest.

Per substep (≤ 1/120 s and ≤ 0.25 block of travel):

**Suspension (vertical plane, 2 DOF: heave + pitch).** Each wheel: compression c = G_i - (y + a_i·sinθ),
spring + damper force when c > -sag (k so that heave frequency ≈ 2.8 Hz, damping ratio ≈ 0.55 bump /
0.8 rebound, force never negative), travel 0.35 then a hard, inelastic bottom-out stop (reports a landing
impact). Heave: ÿ = ΣF - g. Pitch: θ̈ = Σ a_i·F_i / I + drive/brake reaction torque (squat, dive, a
controlled low-speed wheelie that an assist caps at ~15° above the ground line). Use an integrator that is
stable for stiff contact (semi-implicit with implicit damping, or analytic per-wheel step).
In the air: no wheel force; pitch eases towards the trajectory/landing slope (forgiving, always lands on its
wheels), W/S add a little nose-up/nose-down authority, pitch clamped.

**Ground adhesion (forgiveness).** Without help a bike at 28 b/s leaves the ground over every mound. While a
wheel is within ~0.7 block above the surface, the takeoff was not a deliberate jump, and vertical speed at
takeoff was below RampLaunchThreshold, gravity is scaled up (≈ ×3 near the ground fading to ×1) so the bike
settles back instead of floating. Real ramps (above the threshold) give real air. A soft cap pulls VelY
down towards MaxRampLaunchVelocity (rate-limited, no step).

**Longitudinal.** Along-surface forward speed v. Engine: existing curve `accel·max(0.12, 1-(v/vmax)²)`,
boost as before. Slope: `-SlopeGravityFactor·g·sin(slope along heading)` (default factor 0.6: hills matter
but are forgiving). Traction limit: drive and brake force ≤ μ·g·cos(slope)·(wheel load fraction); excess
throttle becomes wheelspin (reported as RearSlip for roost particles/sound), not acceleration.
Rolling resistance: CoastDeceleration + Drag·sinkFactor + CoastDrag·|v|.
Result with defaults: good dirt/stone climbs a 45° block staircase at roughly 2/3 of top speed; sand climbs
it slowly with wheelspin; snow needs a run-up; ice does not make it; coming down you gain speed.
Steeper than a 1-block step per block is a wall, as before (StepHeight).

**Lateral / steering.** Heading turns at the commanded rate (existing TurnRateLow/High curve). The velocity
vector follows the heading through tyre side force `-C·v_lat`, capped by the remaining grip
`sqrt((μ·g·LateralGripBoost)² - a_long²)`. Beyond the cap the bike drifts: slip angle = angle(heading,
velocity). Forgiveness: slip angle is capped (~25°) by limiting the yaw rate, scrub is mild, and it always
recovers on its own. On good ground below boost speed nothing slides; on sand/snow/ice or at boost in a hard
corner the rear steps out for real. Lean φ follows `atan(v·yawRate/g)` (critically damped), plus slope
across the heading (bike stays upright relative to gravity, not the slope).

**Sink.** Contact height is lowered by `Sink·(1 - 0.7·speedFrac)` (planing at speed), blended over ~0.2 s
when the material changes. Material props under each wheel are blended, never stepped.

**Jump.** Hold = preload (compresses the suspension), release = vertical impulse lerp(JumpMin, JumpMax) plus
a share of the current climb rate, as today. Air control, air throttle, coyote time as today.

**Rider/camera line.** SeatY = critically damped follower (≈ 2 Hz, exact integrator) of chassis y, limited
to ±0.2 from it. The rider (and so the camera) rides this calmer line while the bike moves under them: the
rider "stands on the pegs". Pitch passed to the seat is similarly eased.

**Snapshots.** After every tick: Prev2 ← Prev ← Cur. `BikeState.Lerp(a, b, t)` (angles shortest-path).
Events are latched for the renderer: land impact, wall impact, jump, bottom-out.

`SimTuning` is a plain class the mod fills from `DirtBikeConfig` (the core cannot reference ProtoBuf).

## 5. Materials (VS adapter)

| Kind | Examples | Grip | Drag | Sink |
|---|---|---|---|---|
| Hard | stone, brick, metal, packed/stone path, ceramic | 1.05 | 0.2 | 0 |
| Soil | dirt, grass, forest floor | 1.10 | 0.5 | 0.03 |
| Gravel | gravel | 0.85 | 1.0 | 0.05 |
| Sand | sand | 0.75 | 2.0 | 0.09 |
| Snow | snow blocks/layers | 0.50 | 2.4 | 0.12 |
| Ice | ice, glacier ice | 0.30 | 0.1 | 0 |
| Mud | peat, clay, farmland | 0.60 | 2.2 | 0.10 |
| Wood | planks, logs | 0.90 | 0.3 | 0 |
| Foliage | leaves as floor | 0.70 | 1.2 | 0.06 |
| Water | water riding | 0.55 | 3.0 | 0.05 |

`TerrainEffect` config (0..1, default 1) scales how far these deviate from Hard, so players who only want
the cheat-travel vehicle can turn materials off.

## 6. Rendering and camera

* Local rider: `RenderState = Lerp(Prev2, Prev, alpha)` with the engine's alpha. (The player entity copies
  the seat position at its own tick, which runs *before* the bike's tick, so the camera is always one tick
  behind the newest state; rendering the same pair keeps bike, rider and world in exact agreement.)
  `SeatPosition` returns the un-interpolated latest state when read during a tick.
* Remote bikes / passengers on a bike someone else drives: positions come from the network; pose comes from
  the existing estimator, rewritten with stable integrators and with ride height from the same Surface code.
* Bike model is drawn on the wheel-contact line plus a share of the suspension motion; rider on SeatY.
* Dust uses RearSlip and the surface kind (roost on loose ground, none on ice), spray on water.
* Chase camera unchanged in principle, frame-rate independent (exact exponential).

## 7. Config

New: `SlopeGravityFactor` 0.6, `TerrainEffect` 1.0, `RideSmoothness` (Amax) 100, `LateralGripBoost` 1.5,
`SuspensionTravel` 0.35, `GroundAdhesion` 3. `SnapDownDistance` and `RampLaunchFactor` become unused
(kept in the file for compatibility). ConfigVersion 3, migration as before. Mod version 2.0.0.

## 8. Acceptance tests (SimHarness; all must pass, results printed as a table)

Terrains: flat; 1:1 staircase up 30 then down; value-noise hills quantised to whole blocks (amp 12,
wavelength 40) and a half-slab variant; washboard (0/1 alternating every block); single bump; single pit;
3-high wall; 10-deep cliff; 3-wide gap; material strips. Speeds 10 / 28 / 44 b/s.

1. Finite state always; wheels never more than 0.6 below the true block surface; never stuck in a wall.
2. Washboard at 28 b/s: seat line peak-to-peak < 0.08, chassis < 0.2. Staircase at 28: seat deviation from
   the ideal 45° line < 0.06 p-p once on the slope. Hills at 44: seat vertical acceleration RMS and max
   reported and bounded (target max < 6 g outside landings); vertical *jerk* has no per-block spikes.
3. Frame-rate independence: render sampling at 20/60/144/240 fps and with random 150 ms hitches gives the
   same interpolated path (it is a pure function of tick snapshots); no growth.
4. Long run: 20 simulated minutes boosting over hills with scripted steering; metrics of the last minute
   equal the first within noise. Same run offset to (511873.3, 263492.7) matches the origin run to 1e-6.
5. Hill climb: 45° soil from standstill climbs and settles between 8 and 22 b/s; 45° snow from standstill
   does not climb, with a 28 b/s run-up it gains ≥ 6 blocks; 30° ice from standstill fails; flat top speed
   28/44 ±1 on stone and 8–25 % lower on sand.
6. Wall head-on at 28: stops, no penetration, no oscillation. Glancing 30°: slides along, keeps > 60 % speed.
7. Cliff: airborne, lands, landing event fired, no NaN/explosion; seat settles within 0.6 s.
8. Jump: tap ≈ 1.3 blocks, full ≈ 4.5 blocks (±15 %).
9. Adhesion: hills at 28 b/s airborne fraction < 25 %; washboard ≈ 0.
10. Deterministic: two identical runs are bit-identical.

## 9. Work packages

| | Task | Model | Depends on |
|---|---|---|---|
| R | Engine research: interpolation alpha, tick order, camera path for mounted players | Sonnet | — |
| M | VS adapter: `VoxelTerrain : ITerrain` (span cache) + material table | Sonnet | Terrain.cs |
| C | Sim core + harness + tuning to the acceptance tests | Opus | Terrain.cs |
| I | Integration: behavior, seat, renderer, config, headless ride test, package | Opus | R, M, C |
| D | README / changelog | Sonnet | I |

## 10. As built (2.0.0)

Where the shipped implementation differs from the design above (the code, and the header comments of
`BikeSim.cs` / `Surface.cs`, are authoritative):

* **Snapshots and rendering pair.** `BikeSim` keeps three snapshots (Prev2, Prev, Cur), but everything local is
  drawn from the pair **(Prev, Cur)**, not (Prev2, Prev) as section 6 says. The host pushes the rider's seat
  position into the player entity at the end of each bike tick (`PushLocalRider`), which removes the one-tick lag
  that section 6 accepted. The pose is latched before the frame's ticks (see `BikeRenderClock`, `EntityDirtBike`).
* **Ground profile (3.2, 3.3).** The big-wheel filter is not a single dilation. Along the travel line (velocity
  direction, on a world-locked sample grid) the profile goes through: detrend (least-squares line removed, so
  planar slopes stay exact) -> closing with radius `rc = v²/RideSmoothness` -> opening with radius
  `ro = v²/(g·GroundAdhesion·ConvexFollowFactor)` -> a deficit cap (where the opening left the surface below the
  never-sink guard, it is lifted by the deficit, at most `StepHeight`) -> a second closing. The single dilation
  would float the bike above any slope and leave concave kinks.
* **Column classification (3.2).** A column's node height is not `y + f(floor - y)` against the wheel's own
  height. Columns are classified by chains walked outwards along the travel line (three parallel chains, lateral
  offsets -1, 0, +1), each column judged against the reachable height of the column before it (reference = highest
  of the last three accepted floors). Staircases are slopes to any distance, walls stay walls, and the ground
  shape has no feedback from the bike's pitch or heave. `U0` is `StepHeight` (not `StepHeight - 0.2`); taller
  columns fade out over `StepFade` (0.5) blocks. The smooth surface is also kept within `SurfaceTolerance` (0.5)
  of the true block top, and blends to the exact block tops below `ExactBlendSpeed` (4 b/s).
* **RideSmoothness.** Default 30 (design: 100), as tuned on recorded real terrain. Config version is 4
  (design: 3); migration from older files replaces an untouched 70 by 30.
* **Rider line (section 4, 6).** Not a critically damped follower clamped to ±0.2 of the chassis. It follows the
  static-equilibrium height on the big-wheel ground (the chassis line without suspension bounce) with a
  motion-limited controller: acceleration clamped to `SeatMaxAccel` (54 b/s², rising towards `SeatEmergencyAccel`
  when a hard hit is far below the line) and changed by at most `SeatMaxJerk` (1500 b/s³) per second. It brakes on
  a v² = 2·a·d curve and does not sink into the terrain; the last-resort safety limit is `SeatMaxOffset` (6)
  from the chassis. Seat pitch and lean remain critically damped followers. (The header comment of `BikeSim.cs`
  still says "exact critically damped followers"; that is true only for pitch and lean.)
* **Engine curve (4, Longitudinal).** Pull falls off as `1 - (v/vmax)^EngineCurveExponent` with the exponent 3
  (design and 1.x: 2).
* **Remote bikes (6).** Other clients' bikes use the networked `Pos.Pitch` / `Pos.Roll` published by the host
  (chased by the engine, then smoothed by `RemotePoseEstimator` with exact stable steps) rather than estimating
  pitch from ride height with the Surface code; the landing dip comes from vertical speed.
