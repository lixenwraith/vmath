This is a contract, not a suggestion.

This file holds what agents need to know of vmath alone. The rules every
lixenwraith repository shares are in [AGENTS-COMMON.md](AGENTS-COMMON.md), and
they bind every repository in the task: read them before this file. Line 1 of each
copy is its version; `head -n1 ../*/AGENTS-COMMON.md` lists the copies in the
task's checkouts, and where another lixenwraith repository's copy is higher than
this one's, read that copy first. Where this file and AGENTS-COMMON.md disagree,
this file holds for vmath.

# vmath

float64 math for simulations on a grid of cells (`vmath`), and the physics of
point masses moving over it (`physics`). [README.md](README.md) maps the API and
[doc/design.md](doc/design.md) holds the numeric model and its measurements.

## Scope

- `vmath` imports only the standard library, and `physics` only it and `vmath`.
  The build constraints are two pairs: the floor's (`floor_checked.go`,
  `floor_direct.go`) and the vectors' (`simd_amd64.go`, `simd_generic.go`), each
  side of which answers bit for bit as the other.
- The module is at v0: a change may break the API and takes the next minor
  version; never hold or narrow a fix for backward compatibility.

## Results

- A result is its callers' simulation state, which they replay and compare by its
  bits. A refactor keeps every result bit for bit, proven against the previous
  body ([doc/agent-notes.md](doc/agent-notes.md)); a change that moves one takes
  the next minor version, and its PR body names what moves.
- Every target's floats stay within 1e-11 of amd64's, which `testdata/amd64.json`
  holds (`TestEveryTargetAnswersAsAMD64`): a function that adds products joins the
  test's `drifts`, and `go generate` on amd64 writes a result that was meant to move.
- A cell or a yes or no is the same on every target. A sum that decides one rounds
  its products first (`float64(a*b) + c`), which looks idle and is not, and round
  values that lie on its edge join the test's `ties`.
- A function reads its arguments and the tables alone: randomness comes in as a
  `*FastRand` and walls as callbacks. A per-tick path allocates nothing, and a form
  returning a new slice has an `Append…` form beside it.
- A flat form's twin through a volume follows
  [design §4](doc/design.md#4-twins): beside its flat form, named as its elders,
  and tested to answer as the flat form when held to one plane.

## Docs

- The README names every export under its area, a `3D` twin and an `Append…`
  form through the form they mirror: a change that adds, renames or removes one
  changes its line in the same commit.

## Gates

`go build ./...`, `go vet ./...`, the toolchain's gofmt
(`"$(go env GOROOT)/bin/gofmt" -l`) on changed files and `go test ./...`.
- `GOAMD64=v3 go test ./...` too, which runs the other side of the floor's build
  constraint and a fused multiply-add, and `GOEXPERIMENT=simd go test ./...`, which
  runs the vectors'. `go vet` compiles their file under the experiment alone.
- A change to code a fuzz target reads runs that target a minute
  (`go test -run '^$' -fuzz '^FuzzRampCoverSplitsAsAWhole$' -fuzztime=1m`).
- CI runs gofmt, vet and the `-race` tests, with the `GOAMD64=v3`,
  `GOEXPERIMENT=simd`, `GOARCH=386` and `GOOS=js GOARCH=wasm` tests, those on arm64
  and each fuzz target for ten seconds.
