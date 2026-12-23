# Design

What vmath promises, how it keeps each promise, and the measurements behind its
choices. The [README](../README.md) maps the API.

## 1. Numbers

- Every continuous quantity is a `float64`; cells and counts are `int`, and an
  integer pace is `int64`. There is no fixed-point form and no `float32` one.
- `Point` and `Area`, and `Point3` and `Box` in a volume, are cell indices. A
  cell's precise position is its index plus `CellCenter` (`Point.Center`,
  `Point3.Center`); `PointAt` (`PointAt3`) floors back, so -0.5 lies in cell -1.
- The cell aspect stays explicit, an `Aspect` applied to vertical radii,
  weighted distances and projections, never folded into a numeric type.
- `Magnitude` is `math.Sqrt(x*x + y*y)`: a grid's magnitudes are nowhere near
  overflow, and `math.Hypot`'s rescaling costs about 1.7 times as much. A part
  past about 1e±150 squares out of float64's normal range, so lengths,
  normalizing and clamping hold within it.
- `RoundingMargin`, 1e-9: a value up to about 1e4 lying further than this from a
  threshold compares the same however a few float64 operations rounded it, so a
  cheap form of a test decides outside the margin and the exact expression within
  it.
- `DiagonalNum` over `DiagonalDen`, 7/10, scales a radius to its diagonal step in
  integer cells: a float 1/√2 rounds a cell apart past radius 16.

## 2. Determinism

- A result depends on the arguments alone: no clock, no global random stream, no
  map's order, no goroutine. The package state is the tables, written out, and
  `Octants` and `CellFootprint`, which no function reads.
- Within one build on one architecture, the same inputs give the same bits, so a
  caller may keep a result as simulation state and replay it. Changing a result is
  therefore a behavior change, held to the rule in [AGENTS.md](../AGENTS.md). A
  build with vectors gives the bits of one without ([§8](#8-vectors)).
- Across architectures a float may differ: where a multiply fuses into an add
  (arm64, amd64 at `GOAMD64=v3`), two orders of one sum round apart, so programs
  that compare their state are built at one level. Over millions of calls no float
  came out further from amd64's than 6e-14 of the largest number in its call, and a
  test holds every target to 1e-11 (`TestEveryTargetAnswersAsAMD64`). An `int` is 32
  bits on 386, so there an angle past about 1.3e7 radians or a coordinate past 2^31
  converts out of range, and `math.Hypot` runs on the x87.
- What vmath decides by a float, a cell or a yes or no, is the same on every
  architecture for the same arguments, on an edge too: the products of such a sum
  round before they add (`float64(a*b) + c`), which forbids the fusing. Fused, one
  point in 25 exactly on an ellipse fell to the other side, and on arm64 one run in
  15 at a round speed passed through another cell. It costs nothing where nothing
  fuses, and up to 8% at `GOAMD64=v3` (an orbit's samples, an ellipse's test). An
  angle off the sine table stands on `math.Sincos`, which rounds one angle in fifty
  otherwise there, too finely to have moved any of a million cells. A sum a caller
  makes is the caller's to round.
- A NaN, an infinity and what lies past an int's range convert to an int of the
  target's own choosing. Where that would hang, panic or land a body on the wrong
  side, floats are compared before any converts: a body past its bounds by any
  distance lands on the edge it passed, a NaN on the first (a bounce's bounds stay
  short of an int's own ends); a bounce takes 20 sub-steps at any speed past the
  cap; a grid walk with such an end is its start's cell alone, a cast so wide lights
  nothing, and a ray so wide has no cells beside its line.
- Random draws come from explicit `FastRand` streams. `DeriveSeed(root, label)`
  gives each consumer a stream of its own, so one that draws more never shifts
  another's draws; `State` and `SetState` carry a stream's position across a
  transfer, which a seed alone cannot.
- `Hash64` is the same on every platform and in every process, which
  `hash/maphash` is not, so two machines compare its sums.
- `Ramp` keeps a pace in integers (`MicroRate`, `CellSpan`), so every platform
  covers the same distance, truncated toward zero. `Rate` divides through a
  128-bit product; `Cover`'s distance is an `int64` of rate-nanoseconds, about
  9,000 cells a call and 4,600 while easing, past which it wraps. Covered in
  parts, a span leaves the ramp where covering it at once does, but the rate a
  split reads is truncated: the distances differ by up to dt + 1
  rate-nanoseconds, a millionth of a cell over a second. A ramp decoded or built
  with `Done` outside its span stands at the nearer end.

## 3. Tables

- The tables are written out in `lut_table.go` as amd64 computes them unfused,
  below `GOAMD64=v3`, and `go generate` writes them again there
  (`TestTheTablesHoldTheirFormulas -update`). Built at a start they took 36 to
  76 µs and gave a target entries of its own, each an ulp from amd64's:

  ```
                       Sin  Cos  Atan2  ExpDecay
  GOAMD64=v3             9    9     20         0
  arm64, riscv64         9   10     20        34
  386, arm, js/wasm      0    0      0        34
  ```

  `math.Exp` on amd64 takes a path of its own on a CPU with AVX and FMA, so two
  amd64 machines could build two ExpDecay tables as well.
- `SinLUT` and `CosLUT` hold `math.Sin` and `math.Cos` at `TwoPi*i/LUTSize`, 1,024
  bins a turn. `Sin`, `Cos`, `RotateVector` and `Vec3.Rotate` read the bin at the
  floor of the angle's bin index (`lutIndex`), a rotation once for both.
- A sample count dividing `LUTSize` asks for exactly the table's angles, so
  `AppendEllipseGrid` reads them there and its cells are the computed ones bit for
  bit; any other count computes its sines.
- On amd64 below `GOAMD64=v2`, `math.Floor`, as `Ceil` and `Trunc`, is a CPU
  feature test with a call behind it, and inlined in a loop it makes each sine
  wait on the one before. There `lutIndex` truncates and steps down past a
  negative fraction by a borrow: the bin the floor gives on every input, a NaN
  and an angle past an int's range among them (`floor_checked.go`). Every other
  target keeps `math.Floor` (`floor_direct.go`), one instruction on amd64 at v2
  or above, arm64, ppc64, s390x and wasm. A call in a loop, before and after:

  ```
  Sin                      5.5 ns   1.2 ns   (math.Sin 5.4 ns)
  RotateVector             7.5 ns   2.5 ns
  Sin and Cos of an angle  7.8 ns   2.3 ns
  ```

  A collision, which rotates once outside any loop, reads level at 9 ns.
- Not built: the same truncation in `PointAt` reads a third faster alone, but its
  inline cost goes from 12 to 50, `physics.Integrate` (55 to 93) and three more
  stop inlining, and a caller's loop over bodies reads 20 to 40% slower. Truncating
  from zero up alone costs 28 and stops none, and vif's ticks read level to 4%
  slower.
- `SinLerp` and `CosLerp` read between the bins: the nearest bin's entries,
  stepped through the angle left over, r, as sin b + r·cos b and cos b − r·sin b.
  Half a bin out the step misses by r²/2, 4.7e-6, and what it adds beside a tone
  stands 117 dB under it, where the floor's stands 55 dB under. At a bin's own
  angle nothing is left over, and they read the bin's entries, as `Sin` and `Cos`
  do.
- Their bin is no int's: 1.5·2^52 added to the angle in bins rounds it to a whole
  number held in the sum's low bits, so every target, 386 among them, reads the
  same bin up to 2^51 bins either way. Past them the sum's exponent changes, and
  there, as at an infinity and a NaN, the forms are NaN. Past a million turns,
  the angle's rounding into bins adds up to a 2^52nd of it to their error. That
  rounding is explicit (`float64`), or arm64 fuses the product into the
  subtraction that takes the rest, and a bin's own angle keeps one.
- A loop over a turning angle (`BenchmarkSinTurning`), ns a call, medians of
  alternating runs:

  ```
            default  GOAMD64=v3
  SinLerp    1.18     1.17
  Sin        1.21     0.79
  math.Sin   5.71     5.54
  ```

- Not built: a line between two entries of one table, as close and as clean.
  From a 32.32 fixed point it read 1.28 and 1.24 ns and leaves an angle past an
  int64's range to the target's conversion; from the floor, 2.35. The bias with
  no check of the exponent: past 2^52 bins its rest can reach 2^50 bins.
- `Atan2LUT` holds the angle of each ratio in [0, 1]; `Atan2` reduces a vector to
  that octant and maps the angle back. Two infinities lie on the diagonal between
  them, and a NaN gives a NaN.
- `ExpDecayLUT` holds e^(−x/30) at 256 points over [0, 512]; `ExpDecay`
  interpolates between two and holds the last past the range.
- `NormalizeAngle` returns an angle already in the turn as it is, inlined. One of 4
  or more either way, below 2^66, is a whole number of 2^-50, as 2π is, so its rest
  is the remainder of a 128-bit integer division: `math.Mod`'s bits, without that
  loop's pass for every halving (`BenchmarkNormalizeAngle`: in the turn 9.0 to
  1.9 ns, a turn out 20 to 5.3, a Unix clock's seconds 124 to 5.1).
- Not built: `Atan2` on one lookup for both octants, 10% faster summed and 11 to 18%
  slower where the next step waits on it; `CosLUT` read from `SinLUT` a quarter turn
  on, 8 KB for 645 of its 1,024 entries up to 6e-16 away.
- A bin is 0.35°, coarser than a path's bend a step or a slow turn that must add
  up, so three forms compute: `Vec3.RotateSinCos` takes the sine and cosine, exact
  with `math.Sincos`'s and one pair for many vectors; `Basis3`'s turns call
  `math.Sincos`; and `DecayDt` is `math.Exp`, exact at any step where the linear
  drags hold for a short one.

## 4. Twins

- A flat form's twin through a volume sits beside it in the same file, `Vec3`'s
  methods in `vec3.go` aside: `Point3`, `Box` and `Footprint3` for `Point`, `Area`
  and `Footprint`; `Line3` and `GridTraverser3` for the two walks; the methods of
  `Vec3`; the ellipsoid tests; and in `physics` a `3D` twin of each integrator,
  bound, drag, steer, homing, collision and orbit. What is one vector expression
  has none: an impulse is `Vel.Add`, a speed cap `Vel.ClampMagnitude`.
- Held to one plane, a twin answers as its flat form wherever no table rounds an
  angle, and a 3D form treats its three axes alike; tests pin both. They compare
  a float a fused multiply-add can move within 1e-9, and cells, counts and exact
  arithmetic by `==`.
- Two things part by design: a collision's angle spread turns about an axis drawn
  round the direction, a cone where the flat spread is an arc; and a body sunk in
  a wall tests it once an axis a sub-step, three times where the flat one tests
  twice.
- A new twin takes the suffix its elders carry (`Integrate3D`, `ApplyHoming3D`)
  and stands on the flat form's scalar helper where there is one
  (`HomingProfile.arrival`, `impulseMagnitude`, `reflectCell`, `edgeCell`,
  `bounceSteps`, `cellOf`).
- Through a volume only: `Vec3.Cross`, `Basis3`, `Perspective` and `FocalLength`.
  A basis's turn rotates two of its axes in the plane they span, as the flat
  `x·cos − y·sin, x·sin + y·cos` does, and leaves the third its bits;
  `ReflectAxes3D` stands on `ReflectAxis`, which a flat body calls an axis at a
  time.
- Flat only, for want of a use: the arcs, `Ray`, `Octants`, `ShadowCast`,
  `Centroid`, `EllipseAlpha`, a depth in `Aspect`, and a corner diagonal's scale
  (1/√3 beside the 1/√2 of `DiagonalNum`/`DiagonalDen`).

## 5. Walks

- `Line` steps by the integer Bresenham error term: it starts at dx−dy and,
  doubled, steps x above −dy and y below dx, the same rule in every octant, so a
  walk and its reverse can part on a tie. Its state is eight `int32`s in four
  pairs, the shape the compiler keeps in registers, so a span stays under 700
  million cells (`Line3`'s under 2^30), and `Next` returns the walk one cell on.
- `Line3` steps the axis of the longest span every cell and each other axis when
  its error term, started at twice its span less the longest, stands above zero;
  in one plane it walks the cells `Line` does. Its axes are kept from the longest
  span's on, so a step indexes nothing; too large for registers, it steps in place
  (`Advance`). The error terms step by a mask, not a branch: over varied segments
  `BenchmarkLine3` went from 167 to 93 ns a line, and a walk straight along an axis,
  whose branches a predictor learns, reads a third slower.
- `GridTraverser` visits every cell a float segment passes, stepping the axis
  whose next boundary is nearer and both where a corner is crossed exactly; an
  axis that reaches the target's cell stops. `GridTraverser3` steps each axis
  short of the target unless another short of it crosses sooner, so in one plane
  it visits the cells `GridTraverser` does. A walk of a few cells is mostly its
  start, which floors each coordinate once and takes its way by a conditional move;
  looking there for an end in no cell costs it one to two nanoseconds.
- `Ray` answers a step at a time. `Center` and `Cell` inline over a function of the
  fields they read, as the 64-byte receiver was copied each step, and round by
  adding the float64 under a half and truncating, `math.Round`'s integer on every
  input: `BenchmarkRayCenter`, 40 steps, went from 1,175 to 192 ns.
- `ShadowCast` is symmetric shadowcasting clipped to a wedge: an open cell is lit
  where its middle is in sight, a wall where a row reaches it. Where the wedge's
  edge meets a cell boundary, the cell beyond is scanned and not lit, so a gap on
  the edge opens as it would unclipped and two cells there see each other both
  ways; a whole-number spread never meets one. Its pending rows, 14 at most over
  random walls, stay on the stack up to 16.

## 6. Randomness and hashing

- `FastRand` is xorshift64 (13, 17, 5). A seed passes through the SplitMix64
  finalizer (`Mix64`) first, since xorshift64 avalanches poorly on structured
  seeds and shows them as correlated early draws. Zero is the generator's fixed
  point, so `SetState(0)` sets 1. `Intn` is Lemire's multiply-shift, unbiased,
  rejecting with a probability of about n/2^64; `Float64` takes the top 53 bits.
- `DeriveSeed` adds the label's FNV-1a to the root and finalizes the sum, never
  to zero. `MixChain` folds values a SplitMix64 round each, so its result moves
  with every input and with their order.
- `Hash64` is xxHash64's round and avalanche: one multiply, rotate and multiply a
  word of eight bytes. `Bytes` and `Text` fold a short tail as one word and the
  length after it, so two sequences folded in turn cannot meet where one ends;
  only `Sum64` is a hash to compare. A short tail is read by loads that overlap. The
  hash reads about 15 times as fast as FNV-1a on a 181-byte row, 5 GB/s against 0.33
  (`BenchmarkHash64Row`, `BenchmarkFNVRow`), and imports nothing past `math/bits`:
  `encoding/binary` loads a word by the same instruction and adds 12 KB to a small
  program.

## 7. Physics

- Integration is semi-implicit Euler: velocity from acceleration, then position
  from the new velocity. `IntegratePosition` ignores acceleration, for motion a
  controller owns.
- A bound is the first and last cell a body may hold, both inclusive: a position
  past one lands on that edge cell's center with its velocity turned
  (`reflectCell`). It is compared as a float, which needs no floor: a particle's
  integration and two damped bounds went from 8.6 to 6.5 ns, over 1,024 bodies at
  the default `GOAMD64`, and read level at v3, whose floor is one instruction.
- The swept bounce applies acceleration once for the whole step, before it counts
  sub-steps, so the velocity a step reaches never depends on how many the
  anti-tunneling took. Sub-steps hold each move within 0.45 cells, up to 20 of
  them, so past 9 cells a step they grow, and past 20 one can jump a one-cell
  wall; an axis moves at a time, and a wall restores that axis and turns its
  velocity, scaled by the restitution (1 elastic, 0 sticky). The body's cell is
  kept across the moves, so each floors one coordinate, by a truncation (`cellOf`),
  and a step within the limit skips the count: `BenchmarkIntegrateWithBounce` went
  from 35 to 32 ns a body. The wall callback may read or write the body: it is asked
  with the move made and the velocity not yet turned. A projectile that must not
  skip a thin wall walks a `Line` or a `GridTraverser` rather than trusting the cell
  it ends in.
- Homing pulls toward the target at the profile's acceleration and drags a body
  running over its cruise speed, the drag clamped so it never overshoots. Within the
  arrival radius the acceleration ramps down to `ArrivalAccelMin`, the drag up by
  `ArrivalDragBoost` times itself, and the cruise speed to zero, without which a
  body circles its target at cruise forever. Inside the dead zone (0.5 cells unset),
  a body slower than 0.5 cells a second snaps onto the target and stops, unless an
  external acceleration acts on it: the snap would cancel a steady field such as
  wind every step.
- A constant pull with nothing damping the sideways velocity is an orbit, not an
  approach: it sustains a radius of cruise² / acceleration, and the overspeed drag
  never breaks it, as a body circling at its cruise speed is never over it. A
  profile whose sustained radius falls outside its arrival radius circles until
  something else stops it; a cornering brake, a drag scaled by `TurnSeverity`,
  closes it at any distance.
- A collision's impulse runs along the impact direction, its size drawn between
  `ImpulseMin` and `ImpulseMax` and scaled by `MassRatio`, its direction turned
  within `AngleSpread` either way; it adds to the velocity or replaces it. An
  offset hit on a multi-cell body blends in a push away from the hit cell by
  `OffsetInfluence`, and where the two cancel the impact keeps its direction. A nil
  stream draws nothing: the minimum size, no spread. Given no direction, a profile's
  collision pushes along +X, as a soft collision of two bodies on one cell does; the
  bare `CollisionImpulse` returns none.
- Orbits: insertion at the circular speed √(attraction·radius) along the tangent,
  or none on the axis a volume's turns about, attraction toward the center, damping
  of the radial speed alone, which circularizes, and a spring toward a target radius.
- Two directions that cancel, and a cross product along one line, leave rounding
  rather than zero, and normalizing it makes a full-sized push of it. Such a vector
  is told first (`residue`): no part of it is past `RoundingMargin` of the size of
  what canceled.
- Bodies on `Vec3`: inverse-square gravity with the distance clamped at a cell; a
  linear repulsion inside a radius; an elastic collision along the line of centers
  with a restitution; and separation of overlapping spheres by mass share, with a
  sixteenth of a cell to spare.

## 8. Vectors

- `simd/archsimd` compiles under `GOEXPERIMENT=simd` alone, which whoever builds the
  program sets, whatever version `go.mod` names. `simd_amd64.go` holds the kernels
  of such a build, asked of the CPU for AVX2 at each call, and `simd_generic.go`
  their stand-ins elsewhere; a kernel does the leading elements and the plain loop
  the rest, for the same bits. arm64 and wasm take the plain loops, as amd64 does at
  `GOAMD64=v3`, which the experiment slows.
- `AppendUnblockedArcs` packs the ring's flags into words and steps from one change
  of bit to the next, whichever way they are packed: two AVX2 compares for 64 whole,
  or eight bytes at a time by a multiply. `AppendEllipseGrid` samples the table four
  angles at a time. ns a call, for the 64 samples of an orbit:

  ```
                                    before  plain  AVX2
  AppendUnblockedArcs, walls           207     37    33
  AppendUnblockedArcs, open             69     17    10
  AppendEllipseGrid                    168    178   102
  BenchmarkOrbitArcs/reused            468    252   163
  ```

- Not built, each measured slower or level: rows of `EllipseDistSq` (a glow's cells
  1.1 to 1.9 times slower, as the scalar form overlaps the work about it) and four
  `Mix64` at once (1.8 times), either a batch form of the API; `Centroid` (twice as
  fast at 32 cells, level over the few its callers pass); a `Basis3` or `Vec3` in one
  register (158 ns against 2.4, moved in and out).
- Go 1.27.5 restores a goroutine preempted by a signal with its whole vector
  registers in such a build and leaves their upper halves in use, after which code
  mixing AVX and SSE can pay for each switch until something clears them. A loop with
  no Go call in it meets that on any number of cores; one with a call yields there
  first, except in a process held to one core. The experiment alone slows what Go
  writes in AVX, `math.Exp` and so `DecayDt`: a bare loop of it reads 8 ns or, in half
  its runs, up to 750, on a CPU with AVX-512. With `GOAMD64=v3` it slows every fused
  multiply-add as well, `ApplyHoming` from 24 to 355, so never combine the two.
