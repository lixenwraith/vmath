package vmath

import (
	"bytes"
	"math"
	"slices"
	"testing"
)

func TestSampleEllipseGridRejectsInvalidCount(t *testing.T) {
	for _, count := range []int{0, -1} {
		if got := SampleEllipseGrid(0, 0, 4, 2, count); got != nil {
			t.Errorf("SampleEllipseGrid count %d = %v, want nil", count, got)
		}
	}
}

func TestAngleToGridPosUsesCenteredCell(t *testing.T) {
	x, y := AngleToGridPos(math.Pi, 0, 0, 1, 0.5)
	if x != -1 || y != 0 {
		t.Fatalf("AngleToGridPos(pi) = (%d,%d), want (-1,0)", x, y)
	}
}

// TestEllipseSamplesAreTheirAnglesCells: a sample is the cell of its angle's point
// on the ellipse, whether its count reads the sine table, four at a time or one, or
// computes each angle
func TestEllipseSamplesAreTheirAnglesCells(t *testing.T) {
	rng := NewFastRand(0x5a)
	for _, count := range []int{1, 2, 8, EllipseSampleCount, 48, LUTSize} {
		for range 200 {
			cx, cy, rx, ry := rng.Intn(4000)-2000, rng.Intn(4000)-2000, rng.Float64()*300, rng.Float64()*300
			cells := SampleEllipseGrid(cx, cy, rx, ry, count)
			if len(cells) != count {
				t.Fatalf("%d samples of %d", len(cells), count)
			}
			for i, cell := range cells {
				x, y := AngleToGridPos(float64(i)*(TwoPi/float64(count)), cx, cy, rx, ry)
				if cell != [2]int{x, y} {
					t.Fatalf("sample %d of %d about (%d,%d) radii (%v,%v) = %v, want (%d,%d)", i, count, cx, cy, rx, ry, cell, x, y)
				}
			}
		}
	}
}

// TestArcAppendFormsReuseTheirStorage: sampling an orbit, finding its free arcs
// and spreading angles over them after what a caller's storage holds give what
// the allocating forms return, and allocate nothing once the storage has grown.
func TestArcAppendFormsReuseTheirStorage(t *testing.T) {
	rng := NewFastRand(0xa7c)
	var cells [][2]int
	var arcs []ArcSegment
	var angles []float64
	blocked := make([]bool, EllipseSampleCount)
	for round := range 400 {
		for i := range blocked {
			blocked[i] = round%8 != 0 && rng.Intn(1+round%7) == 0
		}
		if round%9 == 1 {
			clear(blocked)
		}
		cx, cy, rx, ry, n := rng.Intn(80), rng.Intn(40), rng.Float64()*9, rng.Float64()*5, 1+rng.Intn(6)
		cells = AppendEllipseGrid(append(cells[:0], [2]int{-1, -1}), cx, cy, rx, ry, EllipseSampleCount)
		arcs = AppendUnblockedArcs(append(arcs[:0], ArcSegment{Length: -1}), blocked)
		angles = AppendDistributedAngles(append(angles[:0], -1), arcs[1:], n)
		want := FindUnblockedArcs(blocked)
		if !slices.Equal(cells[1:], SampleEllipseGrid(cx, cy, rx, ry, EllipseSampleCount)) || !slices.Equal(arcs[1:], want) ||
			!slices.Equal(angles[1:], DistributeAngles(want, n)) {
			t.Fatalf("round %d: the append forms part from the allocating ones over %v", round, blocked)
		}
		if cells[0] != [2]int{-1, -1} || arcs[0].Length != -1 || angles[0] != -1 {
			t.Fatalf("round %d: an append form wrote over what its storage held", round)
		}
	}
	if n := testing.AllocsPerRun(100, func() {
		cells = AppendEllipseGrid(cells[:0], 40, 20, 6, 3, EllipseSampleCount)
		arcs = AppendUnblockedArcs(arcs[:0], blocked)
		angles = AppendDistributedAngles(angles[:0], arcs, 4)
	}); n != 0 {
		t.Fatalf("the append forms allocate %v times a round into grown storage", n)
	}
}

// FuzzUnblockedArcsAreTheRunsRoundTheRing: whichever way the samples are packed,
// the arcs are the runs of free samples met walking the ring once from past its
// first blocked one, and a ring with none is one full circle
func FuzzUnblockedArcsAreTheRunsRoundTheRing(f *testing.F) {
	for _, n := range []int{0, 1, 63, 64, 65, 200} {
		f.Add(make([]byte, n))
		f.Add(bytes.Repeat([]byte{1}, n))
		f.Add(bytes.Repeat([]byte{0, 0, 1}, n/3))
	}
	f.Fuzz(func(t *testing.T, ring []byte) {
		n := len(ring)
		blocked := make([]bool, n)
		for i, b := range ring {
			blocked[i] = b&1 != 0
		}
		var want []ArcSegment
		first, step := slices.Index(blocked, true), TwoPi/float64(n)
		if first < 0 && n > 0 {
			want = []ArcSegment{{EndAngle: TwoPi, Length: TwoPi}}
		} else {
			for i := 1; i <= n; i++ {
				if at := (first + i) % n; blocked[(at+n-1)%n] && !blocked[at] {
					end := at
					for !blocked[end] {
						end = (end + 1) % n
					}
					want = append(want, buildSegment(at, end, step))
				}
			}
		}
		if got := FindUnblockedArcs(blocked); !slices.Equal(got, want) {
			t.Fatalf("%v: arcs %v, want %v", blocked, got, want)
		}
	})
}

// TestNormalizeAngleStaysBelowATurn: an angle a hair below a whole turn, whose sum
// with 2π rounds up to it, wraps to 0, and every other angle wraps as it did
func TestNormalizeAngleStaysBelowATurn(t *testing.T) {
	prior := func(a float64) float64 {
		if a = math.Mod(a, TwoPi); a < 0 {
			a += TwoPi
		}
		return a
	}
	edges := []float64{-5e-324, -1e-20, -1e-16, -0x1p-51, -5e-16, -0x1p-50, math.Copysign(0, -1), 0, TwoPi, -TwoPi, 1e300, -1e300}
	rng := NewFastRand(5)
	for i := range 1_000_000 + len(edges) {
		a := (rng.Float64()*2 - 1) * math.Ldexp(1, rng.Intn(120)-100)
		if i < len(edges) {
			a = edges[i]
		}
		n := NormalizeAngle(a)
		if !(n >= 0 && n < TwoPi) {
			t.Fatalf("NormalizeAngle(%v) = %v, out of [0, 2π)", a, n)
		}
		if p := prior(a); p != TwoPi && math.Float64bits(n) != math.Float64bits(p) {
			t.Fatalf("NormalizeAngle(%v) = %v, was %v", a, n, p)
		}
		if p := prior(a); p == TwoPi && n != 0 {
			t.Fatalf("NormalizeAngle(%v) = %v, want 0 for a sum that rounds to 2π", a, n)
		}
	}
}
