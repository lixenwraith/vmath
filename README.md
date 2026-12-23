# vmath

float64 math for simulations on a grid of cells, and the physics of point masses
moving over it. Pure Go on the standard library alone, deterministic, and free of
allocation on its per-tick paths.

- `vmath`: cells and regions, 2D and 3D vectors, a viewer's basis and
  perspective, table trigonometry, ellipses and arcs, cell walks, rays and
  shadowcasting, seeded random streams, hashing and integer rate ramps.
- `vmath/physics`: a point mass's state and its integration, bounds and swept wall
  bounces, drag, steering and homing, collision impulses, orbits and n-body forces.
  It imports the standard library and `vmath` alone.

It was written for [vif](https://github.com/lixenwraith/vif), a real-time game
whose motion, collisions, sight and randomness run on it, and moved out of vif's
`pkg/` so other programs can use it.

## Install

```
go get github.com/lixenwraith/vmath
```

Go 1.27.5 or newer; no dependencies.

## Conventions

- A cell is a `Point`, an integer column `X` and row `Y`, with `Y` growing down.
  A precise position is in float64 cells: `Point.Center` adds the half cell
  (`CellCenter`) and `PointAt` floors back, so a negative coordinate lands in the
  right cell. Integer cells are indices, never fixed-point numbers.
- Angles are radians turning from +X toward +Y: with `Y` down, clockwise on
  screen. `Atan2` and `NormalizeAngle` return [0, 2π).
- Lengths square a vector's parts, so vector math holds for parts within about
  1e±150.
- Physics runs in cells, cells per second and cells per second squared, with `dt`
  in seconds. A function that changes a `*Kinetic` changes it in place.
- A volume adds a layer, `Z`. A flat form's twin through a volume sits beside it,
  named `…3` or `…3D` or a method of `Vec3` (`Point3`, `Line3`, `Integrate3D`,
  `Vec3.Rotate`), and held to one plane answers as the flat form does, within
  rounding and the two partings [design §4](doc/design.md#4-twins) names.
- A `Basis3` is three unit axes at right angles, X cross Y being Z. A viewer's X
  runs right, its Y down and its Z ahead, as a cell's column, row and layer do, so
  `Perspective` lands a point on its screen with no flip and in one unit both
  ways: `Aspect.FromCircular` makes the y rows.
- `Aspect` is a cell's width over its height. Geometry is authored at
  `RefAspect`, 0.5 for a terminal cell, and its vertical extents scale through it.
- A cell or a yes or no is the same on every architecture, for a point exactly on an
  edge too, and floats agree there to their last few bits:
  [design §2](doc/design.md#2-determinism).
- Randomness enters as a `*FastRand` the caller owns and walls as callbacks:
  nothing reads a clock, a global stream or a map's order.
- `Append…` forms write into the caller's slice and walks are values, so a caller
  stepping every tick allocates nothing. A walk stepped in place (`GridTraverser`,
  `Line3`) is declared before its loop: a `for` clause copies it each turn.
- A build with `GOEXPERIMENT=simd` samples an orbit of 64 (`AppendEllipseGrid`,
  `AppendUnblockedArcs`) on AVX2 where the CPU has it, for the plain loops' bits.
  Whoever builds the program sets it, as they do `GOAMD64`; a module cannot. Go
  1.27.5's experiment can slow `math.Exp`, so `DecayDt`:
  [design §8](doc/design.md#8-vectors).

## vmath

- Constants
  - `TwoPi`; `CellCenter` (0.5); `RoundingMargin` (1e-9, the distance from a
    threshold past which a compare of values up to about 1e4 decides the same
    however its operands rounded); `DiagonalNum`/`DiagonalDen` (7/10, 1/√2 in
    integer cells).
  - Table sizes: `LUTSize` (1024), `LUTMask`, `ExpLUTSize` (256), `ExpLUTMaxInput`
    (512), `ExpLUTDecayK` (30), `EllipseSampleCount` (64).
  - Mixing: `Golden64` (SplitMix64's increment), `FNVOffset64`, `FNVPrime64`.
- Scalars: `Lerp`, `Clamp`, `Sign`, `IntAbs`, `DegToRad`, `RadToDeg`; `Smoothstep`
  (0 to 1 between two values, level at both); `DecayDt` (e^(−rate·dt), the share a
  decay leaves after a step of any length).
- Tables: `Sin` and `Cos` read a 1,024-bin table at the angle's bin, floored, which
  suits cells on a grid; `SinLerp` and `CosLerp` read between its bins, within 5e-6
  of `math.Sin` and NaN past 2^51 bins, for an angle turned a little a step, as a
  tone's is, whose floored steps would be heard. `Atan2(dy, dx)` reduces to an
  octant table, NaN for a NaN; `ExpDecay(n)` is e^(−n/30) interpolated over [0, 512]
  and held past it. The tables are `SinLUT`, `CosLUT`, `Atan2LUT` and `ExpDecayLUT`,
  written out, so every target reads the same entries.
- 2D vectors, as `x, y` pairs: `Magnitude`, `MagnitudeSq`, `Normalize2D` (zero
  stays zero), `ClampMagnitude`, `ScaleVector`, `DotProduct`, `Perpendicular`
  (turned +90°), `RotateVector` (by the table), `Reflect` (off a unit normal).
- 3D vectors, `Vec3`, by its methods: `Add`, `Sub`, `Scale`, `Dot`, `Cross`,
  `Magnitude`, `MagnitudeSq`, `Normalize`, `ClampMagnitude`, `Lerp`, `Reflect`,
  `Rotate` (about a unit axis by the right hand, by the table), `RotateSinCos`
  (the same turn by a sine and cosine, exact with `math.Sincos`'s), `DampDt`,
  `Perspective` (a point in a viewer's axes onto its screen, by a focal length).
- Bases: `Basis3`, three unit axes at right angles: `BasisAlong` (Z along one
  vector and Y toward another: a viewer's look, or a rounded basis squared),
  `Local` and `World` (a vector's parts along the axes, and back), `TurnX`, `TurnY`
  and `TurnZ` (about its own axis by the right hand, exact). `FocalLength`: how far
  ahead a screen stands for a field of view to span an extent.
- Cells and regions
  - `Point`, `Point3`: `Add`, `Sub`, `Center`, `Point.Layer`, `Point3.Flat`;
    `PointAt`, `PointAt3`.
  - `Area` (top-left cell, width, height) and `Box` (a corner, with a depth):
    `Center`, `Contains`, `ContainsPoint`, `RandomPoint` (a one-cell axis draws
    nothing), `DistributePoint` (the cell at an index, row-major and layer by layer,
    a random one for an index outside the region), `Area.Layer`, `Box.Flat`.
  - `Footprint` and `Footprint3`: a body's cells around the header it stands and
    moves by. `At` is the region it covers with its header on a cell; `Valid`,
    `Covers`, `Footprint.Deep`, `Footprint3.Flat`, `CellFootprint`. Their fields
    carry TOML tags.
  - `Centroid`: the mean of cells' centers.
- Shapes: `EllipseInvRadiiSq` once, then `EllipseDistSq` (1 or less inside),
  `EllipseContains`, `EllipseContainsPoint` and `EllipseAlpha`; `CircleContains`;
  `EllipsoidInvRadiiSq`, `EllipsoidDistSq`, `EllipsoidContains`,
  `EllipsoidContainsPoint`. `Aspect`: `Y` and `YInt` scale a vertical extent
  authored at `RefAspect`, `Circular` and `FromCircular` turn a vertical distance
  into horizontal units and back.
- Arcs on an ellipse: `SampleEllipseGrid` (the cells of N samples),
  `FindUnblockedArcs` (blocked samples to free `ArcSegment`s), `DistributeAngles`
  (N angles spread evenly over the free arcs), each with its `Append…` form;
  `TotalArcLength`, `IsFullCircle`, `AngleToEllipsePos`, `AngleToGridPos`,
  `NormalizeAngle`, `AngleDiff` (the shortest turn, in [−π, π]).
- Walks
  - `Line` and `Line3` (`NewLine`, `NewLine3`): a segment's cells by the integer
    Bresenham term, both ends included: `Next` (`Line3.Advance` in place), `X` and
    `Y` or `Point`, `AtEnd`, `Steps`.
  - `GridTraverser` and `GridTraverser3` (`NewGridTraverser`, `NewGridTraverser3`):
    every cell a float segment passes, by a DDA: `Next`, `Pos`. One with an end
    that is a NaN, an infinity or past an int's range is its start's cell alone.
- Rays and sight
  - `Ray`: a strip of cells from a cell along `(DX, DY)` for `Length` steps,
    `Near` cells either side of its line up to step `Knee` and `Far` past it:
    `Center`, `Cell`, `Across`, `Half`, `Contains`, `Run` (the steps before a
    blocked cell), and `Widen` and `Pace`, its width and pace in columns on screen.
  - `ShadowCast`: symmetric shadowcasting over a wedge along an axis direction.
    `Octants`: the eight directions, clockwise from east.
- Randomness: `FastRand`, xorshift64 seeded through SplitMix64, its zero value no
  generator: `NewFastRand`, `Reseed`, `Next`, `Intn` (unbiased), `Float64`
  ([0, 1), 53 bits), `State` and `SetState` to resume a stream.
  `DeriveSeed(root, label)` and `NewSeededRand` give each consumer a stream of
  its own; `Mix64` and `MixChain` fold values into a seed.
- Hashing: `Hash64`, a running 64-bit hash, the same on every platform and in
  every process: `NewHash64`, `Word`, `Bytes`, `Text`, `Sum64`.
- Integer pace: `Ramp`, a rate easing linearly to another over a span: `EaseTo`,
  `Rate`, and `Cover(dt)`, the distance rate times time covers, truncated. A rate
  in `MicroRate` units is a cell a second; `CellSpan` of rate times nanoseconds is
  a cell, and a call covers up to about 9,000 cells, 4,600 while easing.

## vmath/physics

- State: `Kinetic` (`PreciseX`, `PreciseY`, `VelX`, `VelY`, `AccelX`, `AccelY`)
  and `Kinetic3D` (`Pos`, `Vel`, `Accel`, each a `Vec3`); `GridPos`, `SetGridPos`.
- Integration, semi-implicit Euler: `Integrate` and `Integrate3D` return the new
  cell; `IntegratePosition` and `IntegratePosition3D` ignore acceleration.
- Bounds: `ReflectBoundsX`, `ReflectBoundsY` and `ReflectBounds` hold a body to cell
  bounds, both ends inclusive, landing past an edge, by any distance, on the edge
  cell's center with its velocity turned; `ReflectBoundsDampedX`/`Y` and
  `ReflectBounds3D` scale that velocity by a restitution; `ReflectVelocityX`/`Y`;
  `ReflectAxis` holds one coordinate to float bounds, and `ReflectAxes3D` a body's
  three.
- Swept bounce: `IntegrateWithBounce` and `IntegrateWithBounce3D` move a body in
  up to 20 sub-steps of at most 0.45 cells (longer past 9 cells a step, and past
  20 able to jump a one-cell wall), an axis at a time, against its bounds and a
  wall callback (`WallQueryFunc`, `WallQueryFunc3D`) asked about its footprint's
  corner, and count the sub-steps, wall hits and bound reflections in
  `BounceStats` (`Hit` if either).
- Steering and drag: `ApplyLinearDrag`, `ApplyQuadraticDrag`, `TurnSeverity`
  (how far the heading's cosine to a target falls below a threshold) and
  `SpringToRest`, with their `3D` twins; `ScaleVelocity`.
- Homing: a `HomingProfile` holds a cruise speed, an acceleration, an overspeed
  drag, an arrival radius with its drag boost and acceleration floor, and a
  dead-zone snap. `ApplyHoming` and `ApplyHomingScaled` (a speed multiplier, the
  overspeed drag optional) and their twins report when the body settles.
- Collision: a `CollisionProfile` holds a mass ratio, impulse bounds, an angle
  spread, an `ImpulseMode` (`ImpulseAdditive` or `ImpulseOverride`) and an offset
  influence. `ApplyCollision`, `ApplyOffsetCollision` (a hit off a multi-cell
  body's anchor), `ImpulseFromProfile`, `CollisionImpulse`,
  `OffsetCollisionImpulse`, `ApplyImpulseMode` and `CheckSoftCollision` (an
  ellipse overlap and its push), each with a `3D` twin; `ApplyImpulse` adds to the
  velocity.
- Orbits: `OrbitalVelocity`, `OrbitalInsert`, `OrbitalAttraction`, `OrbitalDamp`
  (radial damping), `OrbitalEquilibrium` (a pull toward a radius); each but
  `OrbitalVelocity` has a `3D` twin, and the insertion's turns about an axis.
- Bodies on bare `Vec3`: `GravitationalAccel3D`,
  `GravitationalAccelWithRepulsion3D`, `ElasticCollision3D`, `SeparateOverlap3D`.

## Example

```go
rng := vmath.NewSeededRand(seed, "spawn") // a stream of its own per consumer
start := spawnArea.RandomPoint(rng)

var k physics.Kinetic
physics.SetGridPos(&k, start.X, start.Y)
for range ticks {
	physics.ApplyHoming(&k, targetX, targetY, &profile, dt)
	x, y, stats := physics.IntegrateWithBounce(&k, dt, 0, 0, 0, width-1, 0, height-1, 0.8, isWall)
	// ...
}

// The cells between two points, both included: a line of sight.
for l := vmath.NewLine(x0, y0, x1, y1); ; l = l.Next() {
	if opaque(l.X(), l.Y()) || l.AtEnd() {
		break
	}
}
```

Each package's `example_test.go` holds runnable examples, which pkg.go.dev shows
and `go test` checks.

## Documents

- [doc/design.md](doc/design.md): the numeric model, what is deterministic and
  how, the tables, the twins, the physics' rules and the measurements behind them.
- [AGENTS.md](AGENTS.md): the rules a change follows, and
  [doc/agent-notes.md](doc/agent-notes.md) the traps it meets.

## License

BSD 3-Clause: [LICENSE](LICENSE).
