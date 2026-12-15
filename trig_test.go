package vmath

import (
	"math"
	"testing"
)

// angDelta returns the shortest absolute difference between two radian angles
func angDelta(a, b float64) float64 {
	d := math.Mod(a-b, TwoPi)
	if d > math.Pi {
		d -= TwoPi
	}
	if d < -math.Pi {
		d += TwoPi
	}
	return math.Abs(d)
}

func TestSinCosAgainstMath(t *testing.T) {
	// index truncation bounds the error at one LUT step: 2pi/1024
	const tol = 0.0065
	for i := range 8192 {
		turn := float64(i) / 8192
		rad := turn * TwoPi
		if e := math.Abs(Sin(rad) - math.Sin(rad)); e > tol {
			t.Fatalf("Sin(%v turn) error %g", turn, e)
		}
		if e := math.Abs(Cos(rad) - math.Cos(rad)); e > tol {
			t.Fatalf("Cos(%v turn) error %g", turn, e)
		}
	}
}

func TestSinCosUnitCircle(t *testing.T) {
	for i := range LUTSize {
		s, c := SinLUT[i], CosLUT[i]
		if e := math.Abs(s*s + c*c - 1); e > 1e-6 {
			t.Fatalf("index %d: sin^2+cos^2 off by %g", i, e)
		}
	}
}

// TestSinCosReadTheBinOfAnAnglesFloor holds the table index to the floor of the
// angle's bin on every input: a negative angle takes the bin before it, and a
// NaN, an infinity and an angle past an int's range the bin they always took
func TestSinCosReadTheBinOfAnAnglesFloor(t *testing.T) {
	step := TwoPi / float64(LUTSize)
	for _, a := range []float64{-0.25 * step, -0.75 * step, -1.25 * step, 0, math.Copysign(0, -1), step, -step,
		math.SmallestNonzeroFloat64, -math.SmallestNonzeroFloat64, 1e-30, -1e-30, 0x1p52, -0x1p52, 0x1p62, -0x1p62,
		0x1p63 / radToIndex, -0x1p63 / radToIndex, 0x1p64, -0x1p64, math.MaxFloat64, -math.MaxFloat64,
		math.Inf(1), math.Inf(-1), math.NaN(), math.Copysign(math.NaN(), -1)} {
		checkFloorBin(t, a)
		checkFloorBin(t, math.Nextafter(a, math.Inf(1)))
		checkFloorBin(t, math.Nextafter(a, math.Inf(-1)))
	}
	rng := NewFastRand(0x51C0)
	for range 300_000 {
		checkFloorBin(t, math.Float64frombits(rng.Next()))
		a := (rng.Float64() - 0.5) * math.Ldexp(1, rng.Intn(70))
		edge := math.Round(a*radToIndex) / radToIndex
		checkFloorBin(t, a)
		checkFloorBin(t, edge)
		checkFloorBin(t, math.Nextafter(edge, math.Inf(1)))
		checkFloorBin(t, math.Nextafter(edge, math.Inf(-1)))
	}
}

// FuzzSinCosReadTheBinOfAnAnglesFloor holds the test's rule on the angles the
// fuzzer finds
func FuzzSinCosReadTheBinOfAnAnglesFloor(f *testing.F) {
	for _, a := range []float64{0, math.Copysign(0, -1), -0.25 * TwoPi / LUTSize, 0x1p63 / radToIndex, math.Inf(-1), math.NaN()} {
		f.Add(a)
	}
	f.Fuzz(checkFloorBin)
}

// checkFloorBin fails t unless the index, Sin, Cos and both rotations read a's
// bin at the floor
func checkFloorBin(t *testing.T, a float64) {
	want := int(math.Floor(a*radToIndex)) & LUTMask
	x, y := RotateVector(1, 0, a)
	v := Vec3{X: 1}.Rotate(Vec3{Z: 1}, a)
	if got := lutIndex(a); got != want || Sin(a) != SinLUT[want] || Cos(a) != CosLUT[want] ||
		x != CosLUT[want] || y != SinLUT[want] || v.X != x || v.Y != y {
		t.Helper()
		t.Fatalf("angle %v (bits %#x) reads bin %d, want %d; rotations (%v,%v) and %v", a, math.Float64bits(a), got, want, x, y, v)
	}
}

// TestSinCosLerpWithin5e6OfMathOrNaN holds the forms read between the bins to
// math's sine and cosine up to a million turns either way, across each bin's
// edges and through each whole turn, and to NaN past 2^51 bins, at an infinity
// and at a NaN
func TestSinCosLerpWithin5e6OfMathOrNaN(t *testing.T) {
	step := TwoPi / LUTSize
	for _, a := range []float64{0, math.Copysign(0, -1), math.SmallestNonzeroFloat64, -math.SmallestNonzeroFloat64,
		-0.5 * step, -step, 0x1p31 / radToIndex, -0x1p31 / radToIndex, 0x1p40 / radToIndex, -0x1p40 / radToIndex,
		(0x1p51 - 2) / radToIndex, (-0x1p51 + 2) / radToIndex, (0x1p51 + 2) / radToIndex, (-0x1p51 - 2) / radToIndex,
		0x1p63 / radToIndex, -0x1p63 / radToIndex, math.MaxFloat64, -math.MaxFloat64,
		math.Inf(1), math.Inf(-1), math.NaN(), math.Copysign(math.NaN(), -1)} {
		checkLerp(t, a)
	}
	for _, turn := range []float64{-1e6, -1, 0, 1, 1e6} {
		for i := -2 * 64; i <= 2*64; i++ {
			checkLerp(t, turn*TwoPi+float64(i)*step/64)
		}
	}
	rng := NewFastRand(0x1E4)
	for range 1_000_000 {
		checkLerp(t, (rng.Float64()-0.5)*2e6*TwoPi)
		checkLerp(t, (rng.Float64()-0.5)*4*TwoPi)
	}
}

// FuzzSinCosLerpWithin5e6OfMathOrNaN holds the test's rule on the angles the
// fuzzer finds
func FuzzSinCosLerpWithin5e6OfMathOrNaN(f *testing.F) {
	for _, a := range []float64{0, -0.5 * TwoPi / LUTSize, TwoPi - 1e-12, -1e6 * TwoPi, 0x1p51 / radToIndex, math.Inf(1), math.NaN()} {
		f.Add(a)
	}
	f.Fuzz(checkLerp)
}

// checkLerp fails t unless SinLerp and CosLerp of a lie within 5e-6 of math's,
// or 4.71e-6 and a 2^52nd of a where that is more, up to 2^51 bins either way, and
// are NaN past them; within a bin of 2^51 either answer holds
func checkLerp(t *testing.T, a float64) {
	s, c := SinLerp(a), CosLerp(a)
	nan := math.IsNaN(s) && math.IsNaN(c)
	tol := max(5e-6, 4.71e-6+math.Abs(a)*0x1p-52)
	near := math.Abs(s-math.Sin(a)) <= tol && math.Abs(c-math.Cos(a)) <= tol
	switch bins := math.Abs(a * radToIndex); {
	case bins <= 0x1p51-1 && near, bins >= 0x1p51+1 && nan, math.IsNaN(bins) && nan:
	case bins > 0x1p51-1 && bins < 0x1p51+1 && (near || nan):
	default:
		t.Helper()
		t.Fatalf("angle %v (%v bins): SinLerp %v, CosLerp %v, want %v and %v within %g", a, bins, s, c, math.Sin(a), math.Cos(a), tol)
	}
}

// TestSinCosLerpReadABinsEntriesAtItsOwnAngle holds the forms, where an angle
// has nothing left over, to its bin's entries on every target up to 2^51 bins,
// and to Sin's and Cos's within an int's range
func TestSinCosLerpReadABinsEntriesAtItsOwnAngle(t *testing.T) {
	var ks []int64
	for k := range int64(3 * LUTSize) {
		ks = append(ks, k, -k-1)
	}
	for _, base := range []int64{1e6 * LUTSize, 1 << 31, 1 << 40, 1<<51 - LUTSize} {
		for j := range int64(LUTSize) {
			ks = append(ks, base+j, -base-j)
		}
	}
	read := 0
	for _, k := range ks {
		a0 := float64(k) / radToIndex
		found := false
		for _, a := range []float64{a0, -a0, math.Nextafter(a0, 0), math.Nextafter(a0, math.Inf(int(k)))} {
			if a*radToIndex != float64(k) {
				continue
			}
			found = true
			s, c := SinLerp(a), CosLerp(a)
			if i := k & LUTMask; s != SinLUT[i] || c != CosLUT[i] ||
				k >= math.MinInt32 && k <= math.MaxInt32 && (s != Sin(a) || c != Cos(a)) {
				t.Fatalf("angle %v (bin %d): SinLerp %v, CosLerp %v, want %v and %v", a, k, s, c, SinLUT[i], CosLUT[i])
			}
		}
		if found {
			read++
		}
	}
	if read < len(ks)*3/4 {
		t.Fatalf("found the own angles of %d bins of %d", read, len(ks))
	}
}

func TestAtan2Range(t *testing.T) {
	rng := NewFastRand(0xA7A2)
	for range 50000 {
		dx := float64(signedRand(rng, 1<<33))
		dy := float64(signedRand(rng, 1<<33))
		if a := Atan2(dy, dx); a < 0 || a >= TwoPi {
			t.Fatalf("Atan2(%v,%v) = %v out of [0, 2pi)", dy, dx, a)
		}
	}
	// regression: near-zero |dy| with dx > 0 quantized the ratio to zero and
	// returned a full rotation instead of zero
	if a := Atan2(-1, 1<<40); a != 0 {
		t.Fatalf("Atan2 Q4 boundary = %v, want 0", a)
	}
}

func TestAtan2Axes(t *testing.T) {
	cases := []struct{ dy, dx, want float64 }{
		{0, 0, 0}, {0, 1, 0}, {1, 0, math.Pi / 2},
		{0, -1, math.Pi}, {-1, 0, 3 * math.Pi / 2},
	}
	for _, c := range cases {
		if got := Atan2(c.dy, c.dx); math.Abs(got-c.want) > 1e-12 {
			t.Errorf("Atan2(%v,%v) = %v, want %v", c.dy, c.dx, got, c.want)
		}
	}
}

func TestAtan2AgainstMath(t *testing.T) {
	// one octant spans 1024 entries: |d atan/dr| <= 1 bounds the error at 1/1023
	const tol = 0.0025
	rng := NewFastRand(0xA7A3)
	for range 50000 {
		dx := float64(signedRand(rng, 1<<33))
		dy := float64(signedRand(rng, 1<<33))
		if dx == 0 && dy == 0 {
			continue
		}
		if e := angDelta(Atan2(dy, dx), math.Atan2(dy, dx)); e > tol {
			t.Fatalf("Atan2(%v,%v) delta %g", dy, dx, e)
		}
	}
}

func TestExpDecayBoundsAndMonotonicity(t *testing.T) {
	if got := ExpDecay(0); got != 1.0 {
		t.Errorf("ExpDecay(0) = %v, want 1", got)
	}
	prev := math.Inf(1)
	for c := range ExpLUTMaxInput + 64 {
		v := ExpDecay(c)
		if v < 0 || v > 1.0 {
			t.Fatalf("ExpDecay(%d) = %v out of [0, 1]", c, v)
		}
		if v > prev {
			t.Fatalf("ExpDecay not monotonic at %d: %v > %v", c, v, prev)
		}
		prev = v
	}
}

func TestExpDecayAgainstMathExp(t *testing.T) {
	for _, c := range []int{0, 1, 10, 30, 100, 255, 400, 511, 512, 5000} {
		x := float64(min(c, ExpLUTMaxInput))
		want := math.Exp(-x / ExpLUTDecayK)
		got := ExpDecay(c)
		if math.Abs(got-want) > want*5e-3+1e-9 {
			t.Errorf("ExpDecay(%d) = %g, want %g", c, got, want)
		}
	}
}
