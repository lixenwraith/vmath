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
  a subtraction too, on either side, and no test here runs there.
  `GOARCH=arm64 go build -gcflags=-S` shows `FMSUBD` or `FNMSUBD` where it
  happens, and a `float64(…)` around the product stops it.
- `GOOS=js GOARCH=wasm go test` runs under node with `$(go env GOROOT)/lib/wasm`
  on `PATH`, but a container's environment overflows its argument limit: run it
  under `env -i` with `HOME`, `PATH` and `GOCACHE` alone.
- Whether a build fuses is probed with a multiply-add of a `//go:noinline`
  function's arguments (`fuses`): amd64 folds a package variable's load into its
  `MULSD`, a form that never fuses at v3. Ubuntu's `qemu-user-static` runs an
  arm64 or riscv64 test binary here (`qemu-aarch64-static w.test`), fused as the
  hardware fuses.

## Measuring

- `GODEBUG=inittrace=1` prints each package's init: its time, bytes and
  allocations.
- A benchmark that feeds a pure function constants measures nothing: the call
  folds at compile time, and a sine fed a constant read 0.9 ns where, in the same
  build, one fed a variable read 5.5. Feed package variables, and read a loop over
  varied inputs beside the lone call, since inlining and what one iteration waits
  on differ there.
- Benchmarks in a cloud container move a fifth between runs: build main's and the
  branch's test binaries (`go test -c`, main's in a `git worktree`) and compare
  medians of alternating runs.
- The compiler keeps a struct in registers only up to four pointer-words, 32 bytes
  on a 64-bit target and 16 on 386, four fields a level and no array of more than
  one element, which is `Line`'s eight `int32`s in four pairs. A larger walk steps
  in place through a pointer method and names its fields: `Line3` read 68 µs over
  the bench segments as arrays stepped by value, 106 as named fields by value and
  10 as named fields in place (`Advance`).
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
