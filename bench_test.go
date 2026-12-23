package vmath

import (
	"math"
	"testing"
)

// sink prevents dead-code elimination of pure arithmetic benchmarks, and the
// inputs are variables so that no call folds to its constant at compile time
var (
	sinkI int64
	sinkF float64
	sinkB bool

	bfx, bfy = 7.25, 3.5
	bfCount  = 137
	// bfTurn is a 440 Hz tone's turn a sample at 44.1 kHz
	bfTurn = TwoPi * 440 / 44100
)

func BenchmarkMagnitude(b *testing.B) {
	for b.Loop() {
		sinkF = Magnitude(bfx, bfy)
	}
}

func BenchmarkMagnitudeHypot(b *testing.B) {
	for b.Loop() {
		sinkF = math.Hypot(bfx, bfy)
	}
}

func BenchmarkNormalize2D(b *testing.B) {
	for b.Loop() {
		sinkF, _ = Normalize2D(bfx, bfy)
	}
}

func BenchmarkSin(b *testing.B) {
	for b.Loop() {
		sinkF = Sin(bfx)
	}
}

func BenchmarkSinStdlib(b *testing.B) {
	for b.Loop() {
		sinkF = math.Sin(bfx)
	}
}

// BenchmarkSinTurning fills a buffer from an angle turning a tone's step a
// sample, as an oscillator does, and reports a call's share of it
func BenchmarkSinTurning(b *testing.B) {
	var buf [1024]float64
	perCall := func(b *testing.B) {
		b.ReportMetric(float64(b.Elapsed().Nanoseconds())/float64(b.N*len(buf)), "ns/call")
	}
	b.Run("SinLerp", func(b *testing.B) {
		for b.Loop() {
			for i, a := 0, bfx; i < len(buf); i, a = i+1, a+bfTurn {
				buf[i] = SinLerp(a)
			}
		}
		perCall(b)
	})
	b.Run("Sin", func(b *testing.B) {
		for b.Loop() {
			for i, a := 0, bfx; i < len(buf); i, a = i+1, a+bfTurn {
				buf[i] = Sin(a)
			}
		}
		perCall(b)
	})
	b.Run("math.Sin", func(b *testing.B) {
		for b.Loop() {
			for i, a := 0, bfx; i < len(buf); i, a = i+1, a+bfTurn {
				buf[i] = math.Sin(a)
			}
		}
		perCall(b)
	})
	sinkF = buf[1]
}

func BenchmarkAtan2(b *testing.B) {
	for b.Loop() {
		sinkF = Atan2(bfy, bfx)
	}
}

func BenchmarkAtan2Stdlib(b *testing.B) {
	for b.Loop() {
		sinkF = math.Atan2(bfy, bfx)
	}
}

func BenchmarkEllipseContains(b *testing.B) {
	invRx, invRy := EllipseInvRadiiSq(5, 2.5)
	for b.Loop() {
		sinkB = EllipseContains(bfx, bfy, invRx, invRy)
	}
}

func BenchmarkGridTraverser(b *testing.B) {
	n := 0
	for b.Loop() {
		tr := NewGridTraverser(2.5, 3.5, 40.5, 28.5)
		for tr.Next() {
			n++
		}
	}
	sinkI = int64(n)
}

func BenchmarkGridTraverser3(b *testing.B) {
	n := 0
	for b.Loop() {
		tr := NewGridTraverser3(Vec3{2.5, 3.5, 1.5}, Vec3{40.5, 28.5, 9.5})
		for tr.Next() {
			n++
		}
	}
	sinkI = int64(n)
}

// BenchmarkOrbitArcs is what an orb update samples: an orbit's cells, the free
// arcs among them and three angles spread over those, into fresh storage and
// into a caller's
func BenchmarkOrbitArcs(b *testing.B) {
	blocked := make([]bool, EllipseSampleCount)
	for i := range blocked {
		blocked[i] = i%11 < 3
	}
	b.Run("fresh", func(b *testing.B) {
		b.ReportAllocs()
		for b.Loop() {
			cells := SampleEllipseGrid(40, 20, 6, 3, EllipseSampleCount)
			sinkI = int64(len(cells) + len(DistributeAngles(FindUnblockedArcs(blocked), 3)))
		}
	})
	b.Run("reused", func(b *testing.B) {
		var cells [][2]int
		var arcs []ArcSegment
		var angles []float64
		b.ReportAllocs()
		for b.Loop() {
			cells = AppendEllipseGrid(cells[:0], 40, 20, 6, 3, EllipseSampleCount)
			arcs = AppendUnblockedArcs(arcs[:0], blocked)
			angles = AppendDistributedAngles(angles[:0], arcs, 3)
			sinkI = int64(len(cells) + len(angles))
		}
	})
}

// BenchmarkNormalizeAngle wraps an angle in the turn, one a turn out and one as far
// out as a clock in seconds since 1970 turns it
func BenchmarkNormalizeAngle(b *testing.B) {
	for _, c := range []struct {
		name  string
		angle float64
	}{{"in", 3.5}, {"out", 7.25}, {"clock", 1.7e9}} {
		b.Run(c.name, func(b *testing.B) {
			angle := c.angle
			for b.Loop() {
				sinkF = NormalizeAngle(angle)
			}
		})
	}
}

// BenchmarkRayCenter walks rays of 40 steps in 256 directions
func BenchmarkRayCenter(b *testing.B) {
	rng, rays, n := NewFastRand(0x7a), [256]Ray{}, 0
	for i := range rays {
		rays[i] = Ray{X: 100, Y: 30, DX: rng.Float64() - 0.5, DY: rng.Float64() - 0.5, Length: 40, Knee: 8, Far: 2}
	}
	i := 0
	for b.Loop() {
		r := &rays[i&255]
		for step := 1; step <= r.Length; step++ {
			x, y := r.Center(step)
			n += x ^ y
		}
		i++
	}
	sinkI = int64(n)
}

// BenchmarkShadowCast lights a quarter of a 200x60 map past scattered walls
func BenchmarkShadowCast(b *testing.B) {
	wall := func(x, y int) bool { return x < 0 || y < 0 || x >= 200 || y >= 60 || Mix64(uint64(y*200+x))&15 == 0 }
	n := 0
	b.ReportAllocs()
	for b.Loop() {
		ShadowCast(100, 30, 1, 0, 0.5, 100, wall, func(x, y int) { n++ })
	}
	sinkI = int64(n)
}

func BenchmarkExpDecay(b *testing.B) {
	for b.Loop() {
		sinkF = ExpDecay(bfCount)
	}
}
