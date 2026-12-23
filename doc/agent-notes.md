# Agent Notes

What agents working on vmath learned that no rule in [AGENTS.md](../AGENTS.md) and
no document states: the traps a task meets, and how to check them. When a task
teaches you one, add it in the same PR, one bullet under its topic; delete a note
that proves wrong or that a document now states.

## Results

- A refactor is compared with its previous body, kept in a scratch test, on random
  inputs by `math.Float64bits`, negative zeros among them: `v -= v*0` turns a
  negative zero positive, so a branch that skips a subtraction is not one that
  subtracts nothing.
- A term hoisted out of a float sum keeps the sum's bits only in the sum's own
  order, `(a+b)+c`; a table or an angle identity in its place moves cells.
- Each side of the floor's build constraint runs only where its build does:
  `go test ./...` on amd64 tests the checked index, and `GOAMD64=v3` the direct
  floor and the fused multiply-add a twin's 1e-9 tolerance is for.
- amd64 at v3 fuses a multiply into an add alone; arm64 and riscv64 fuse one into
  a subtraction too, on either side, so a cross product of parallel vectors is no
  zero there. CI tests arm64 alone of the two: run riscv64's under qemu.
  `GOARCH=arm64 go build -gcflags=-S` shows `FMSUBD` or `FNMSUBD` where it
  happens, and a `float64(…)` around the product stops it. Doubling a product by
  adding it to itself, as a division by 0.5 compiles, rounds alike fused or not.
- Vectors drawn at random are never parallel, so they do not show a sum that cancels
  on one target and leaves rounding on another: draw some along those before them,
  as `drawer` does.
- Which product of a sum fuses follows the code around it. Testing a vector's
  `MagnitudeSq` before normalizing it moved the normal's last bit at v3 and on
  arm64, and testing its parts (`residue`) did not. The sum may be a caller's own: a
  new body for an inlined bound moves the damping a caller writes after it, which no
  lone call shows, so replay a program that inlines it at v3 and on arm64.
- A function that inlines and ends in a product is part of its caller's sum where a
  build fuses: an early return added to `Smoothstep` kept its own bits and moved
  tunnel's on arm64, which a test of lone calls cannot see. In the same way
  `k.VelX += e` through a pointer never fuses at v3 and a local's sum does.
- `GOOS=js GOARCH=wasm go test` runs under node with `$(go env GOROOT)/lib/wasm`
  on `PATH`, but a container's environment overflows its argument limit: run it
  under `env -i` with `HOME`, `PATH` and `GOCACHE` alone.
- Whether a build fuses is probed with a multiply-add of a `//go:noinline`
  function's arguments (`fuses`): amd64 folds a package variable's load into its
  `MULSD`, a form that never fuses at v3. Ubuntu's `qemu-user` (after
  `apt-get update`) runs an arm64 or riscv64 test binary here
  (`qemu-aarch64 w.test`), fused as the hardware fuses.
- What converts a float to an int, indexes by one or walks to one is driven with
  NaN, both infinities, 1e19 and the ends of each int's range, on amd64, 386 and
  arm64: each converts them otherwise, so a hang on one is a wrong cell on another.

## Measuring

- `GODEBUG=inittrace=1` prints each package's init: its time, bytes and
  allocations.
- A benchmark that feeds a pure function constants measures nothing: the call
  folds at compile time, and a sine fed a constant read 0.9 ns where, in the same
  build, one fed a variable read 5.5. Feed package variables, and read a loop over
  varied inputs beside the lone call, since inlining and what one iteration waits
  on differ there.
- Benchmarks in a cloud container move a fifth between runs, and by half for minutes
  at a time: build main's and the branch's test binaries (`go test -c`, main's in a
  `git worktree`) and compare medians and minimums of alternating runs. Where code
  falls moves a small one by a fifth as well: `Centroid`'s loop reads 26 or 46 ns by
  the binary it is in. Link with `-ldflags=-randlayout=N` for a few N to tell.
- A benchmark that sums results hides what the next step waits for, and one over a
  few inputs is learned by the branch predictor: time a loop shaped as the caller's
  over thousands of them.
- The compiler keeps a struct in registers only up to four pointer-words, 32 bytes
  on a 64-bit target and 16 on 386, four fields a level and no array of more than
  one element, which is `Line`'s eight `int32`s in four pairs. A larger walk steps
  in place through a pointer method and names its fields: `Line3` read 68 µs over
  the bench segments as arrays stepped by value, 106 as named fields by value and
  10 as named fields in place (`Advance`). Such a walk declared in a `for` clause is
  copied each turn, 20 ns a cell against 8. An inlined method with a value receiver
  can copy a large struct too: `Ray`'s unexported ones take a pointer or its fields.
- `Ray.Center` and `Ray.Cell` inline at a cost of 79 of the budget's 80, and the
  bounces' `move` at 144 of the 160 a closure called more than once has: at 164 it
  became calls, a bounce a fifth slower. Read `-gcflags=-m=2` after an edit there.
- `Vec3.Rotate` standing on `RotateSinCos` keeps its bits, on twenty million
  random inputs at both `GOAMD64` levels, but neither inlines, the formula costing
  121 against a budget of 80, and the second call reads 3 to 4% slower, 0.2 ns a
  turn: each keeps the formula.
- An angle a benchmark's inner loop turns in its body (`a += step`) was spilled
  to the stack each sample, and every table form read the store and reload's
  2.2 ns; turned in the `for` clauses (`i, a = i+1, a+step`) it stays in a
  register, and they read 0.8 to 1.3.
- A constant a helper returns on a cold branch, `math.NaN()`'s, is held in a
  register through the caller's loop, and the hot path moves around it each
  turn: `SinLerp` read 1.33 ns a call so, and 1.17 making its NaN on the branch.
  A helper that returns its index from two paths keeps the caller's bounds
  check: take the index before the branch.
- An `Append…` form leaks `dst` only to its result, so a caller's `var buf [N]T`
  passed as `buf[:0]` stays on its stack, which `-gcflags=-m` printing no
  `moved to heap` confirms. Growing a slice once and writing each element in place
  beats appending one a sample: it took `AppendEllipseGrid` from 620 to 310 ns for
  64 samples, before the table path.

## Vectors

- Random inputs never land a sample on a cell's edge, so they cannot tell a fused
  multiply-add from a rounded one: search for the radius that puts it there.
- At every `GOAMD64` the compiler moves scalar floats, zeroes arrays and copies
  structs by SSE, and one such move in an AVX loop made it 18 times slower. Load a
  float as a `uint64` through a cast table (`math.Float64bits` still moves it by
  SSE), declare arrays before the first vector, end on `ClearAVXUpperBits`, and look
  for `MOVSD`, `MOVUPS` and `XORPS` in the loop with `go tool objdump`.
- Four 8-byte stores read back as one 32-byte load stall on store forwarding: set
  lanes with `SetElem` and `SetHi`.
- `GODEBUG=cpu.avx2=off` runs a vector build's plain paths.
- A slow reading in a vector build may be the preemption of
  [design §8](design.md#8-vectors): `GODEBUG=asyncpreemptoff=1` rules it out. A
  benchmark pinned to one core meets it where the program it stands for would not,
  vif's storm halo reading 87 µs pinned and 16 free: time a vector build on two cores
  or more.
