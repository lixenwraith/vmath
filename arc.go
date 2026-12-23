package vmath

import (
	"math"
	"math/bits"
	"slices"
	"unsafe"
)

// ArcSegment represents a contiguous unblocked arc on an ellipse in radians
type ArcSegment struct {
	StartAngle float64
	EndAngle   float64
	Length     float64
}

// SampleEllipseGrid returns grid coordinates for N points along an ellipse
func SampleEllipseGrid(centerX, centerY int, radiusX, radiusY float64, count int) [][2]int {
	if count <= 0 {
		return nil
	}
	return AppendEllipseGrid(make([][2]int, 0, count), centerX, centerY, radiusX, radiusY, count)
}

// AppendEllipseGrid is SampleEllipseGrid after what dst holds, in its storage: for
// a caller sampling every tick. A count dividing the sine table samples the
// table's own angles, so it reads their sines there.
func AppendEllipseGrid(dst [][2]int, centerX, centerY int, radiusX, radiusY float64, count int) [][2]int {
	if count <= 0 {
		return dst
	}
	cx, cy := (Point{X: centerX, Y: centerY}).Center()
	n := len(dst)
	dst = slices.Grow(dst, count)[:n+count]
	cells := dst[n:]
	if LUTSize%count == 0 {
		stride := LUTSize / count
		for i := ellipseCells(cells, cx, cy, radiusX, radiusY, stride); i < len(cells); i++ {
			bin := i * stride & LUTMask
			dx, dy := float64(CosLUT[bin]*radiusX), float64(SinLUT[bin]*radiusY) // one cell on every target
			cells[i] = [2]int{int(math.Floor(cx + dx)), int(math.Floor(cy + dy))}
		}
		return dst
	}
	angleStep := TwoPi / float64(count)
	for i := range cells {
		sin, cos := math.Sincos(float64(i) * angleStep)
		dx, dy := float64(cos*radiusX), float64(sin*radiusY)
		cells[i] = [2]int{int(math.Floor(cx + dx)), int(math.Floor(cy + dy))}
	}
	return dst
}

// FindUnblockedArcs converts blocked bitmap to contiguous unblocked segments
func FindUnblockedArcs(blocked []bool) []ArcSegment { return AppendUnblockedArcs(nil, blocked) }

// AppendUnblockedArcs is FindUnblockedArcs into dst's storage
func AppendUnblockedArcs(dst []ArcSegment, blocked []bool) []ArcSegment {
	n := len(blocked)
	if n == 0 {
		return dst
	}
	// The samples pass as bits, 64 at a time, and a bit unlike the one before it opens
	// or closes a free run. A run open at the end goes on round to the first blocked
	// sample, as does one the start cut, so both close last, as one.
	angleStep := TwoPi / float64(n)
	first, start, last := -1, -1, uint64(1)
	if blocked[0] {
		first = 0
	}
	for base := 0; base < n; base += 64 {
		size := min(n-base, 64)
		word := flagBits(blocked[base : base+size])
		turns := (word ^ (word<<1 | last)) & (math.MaxUint64 >> (64 - size))
		last = word >> 63
		for ; turns != 0; turns &= turns - 1 {
			i := base + bits.TrailingZeros64(turns)
			if start < 0 {
				start = i
				continue
			}
			if first < 0 {
				first = i
			} else {
				dst = append(dst, buildSegment(start, i, angleStep))
			}
			start = -1
		}
	}
	switch {
	case first < 0:
		return append(dst, ArcSegment{StartAngle: 0, EndAngle: TwoPi, Length: TwoPi})
	case start >= 0:
		return append(dst, buildSegment(start, first, angleStep))
	case first > 0:
		return append(dst, buildSegment(0, first, angleStep))
	}
	return dst
}

// packFlags is up to 64 flags as bits, the first the lowest: eight bytes of 0 or 1,
// as a bool is held, multiplied into the top byte at a time
func packFlags(flags []bool) (word uint64) {
	b := unsafe.Slice((*byte)(unsafe.Pointer(unsafe.SliceData(flags))), len(flags))
	i := 0
	for ; len(b) >= 8; b, i = b[8:], i+8 {
		eight := uint64(b[0]) | uint64(b[1])<<8 | uint64(b[2])<<16 | uint64(b[3])<<24 |
			uint64(b[4])<<32 | uint64(b[5])<<40 | uint64(b[6])<<48 | uint64(b[7])<<56
		word |= eight * 0x0102040810204080 >> 56 << (i & 63)
	}
	for k, flag := range b {
		word |= uint64(flag) << ((i + k) & 63)
	}
	return word
}

func buildSegment(start, end int, angleStep float64) ArcSegment {
	startAngle := float64(start) * angleStep
	endAngle := float64(end) * angleStep
	length := endAngle - startAngle
	if length <= 0 {
		length += TwoPi
	}
	return ArcSegment{StartAngle: startAngle, EndAngle: endAngle, Length: length}
}

// TotalArcLength returns sum of all segment lengths in radians
func TotalArcLength(segments []ArcSegment) float64 {
	var total float64
	for _, s := range segments {
		total += s.Length
	}
	return total
}

// IsFullCircle returns true if segments cover entire orbit
func IsFullCircle(segments []ArcSegment) bool {
	// Tolerance for float inaccuracies
	return len(segments) == 1 && segments[0].Length >= TwoPi-0.0001
}

// NormalizeAngle wraps angle to [0, 2π): an angle within 5e-16 below a whole
// number of turns, whose sum with 2π rounds up to it, wraps to 0
func NormalizeAngle(angle float64) float64 {
	if angle >= 0 && angle < TwoPi {
		return angle
	}
	return wrapAngle(angle)
}

// turnUnits is 2π in units of 2^-50, its last place. An angle of 4 or more is a
// whole number of them too, so its rest is a remainder of integers, and exact.
const turnUnits = 0x1921FB54442D18

// wrapAngle is NormalizeAngle of an angle outside the turn, apart so that the check
// inlines. The rest is math.Mod's to the bit, without a pass of its loop for every
// halving of the angle.
func wrapAngle(angle float64) float64 {
	b := math.Float64bits(angle)
	if e := int(b>>52&0x7FF) - (1023 + 2); e >= 64 {
		angle = math.Mod(angle, TwoPi)
	} else if e >= 0 {
		m := b&(1<<52-1) | 1<<52
		_, rest := bits.Div64(m>>(64-e), m<<e, turnUnits)
		angle = math.Copysign(float64(int64(rest))*0x1p-50, angle)
	}
	if angle < 0 {
		angle += TwoPi
		if angle == TwoPi {
			angle = 0
		}
	}
	return angle
}

// AngleDiff returns shortest signed difference between angles in [-π, π]
func AngleDiff(from, to float64) float64 {
	diff := NormalizeAngle(to) - NormalizeAngle(from)
	if diff > math.Pi {
		diff -= TwoPi
	} else if diff < -math.Pi {
		diff += TwoPi
	}
	return diff
}

// DistributeAngles calculates N evenly-spaced angles within arc segments [0, 2π)
func DistributeAngles(segments []ArcSegment, count int) []float64 {
	if count <= 0 || len(segments) == 0 {
		return nil
	}
	return AppendDistributedAngles(make([]float64, 0, count), segments, count)
}

// AppendDistributedAngles is DistributeAngles into dst's storage, appending nothing
// for no segments
func AppendDistributedAngles(dst []float64, segments []ArcSegment, count int) []float64 {
	if len(segments) == 0 {
		return dst
	}
	totalArc := TotalArcLength(segments)
	spacing := totalArc / float64(count)
	startOffset := spacing / 2.0
	for i := range count {
		angle := 0.0
		if totalArc > 0 {
			pos := startOffset + float64(i)*spacing
			if pos >= totalArc {
				pos = math.Mod(pos, totalArc)
			}
			angle = arcPositionToAngle(segments, pos)
		}
		dst = append(dst, angle)
	}
	return dst
}

func arcPositionToAngle(segments []ArcSegment, pos float64) float64 {
	var cumulative float64
	for _, seg := range segments {
		if pos <= cumulative+seg.Length {
			offset := pos - cumulative
			return NormalizeAngle(seg.StartAngle + offset)
		}
		cumulative += seg.Length
	}
	if len(segments) > 0 {
		return segments[0].StartAngle
	}
	return 0.0
}

// AngleToEllipsePos converts angle to precise position on ellipse in float64
func AngleToEllipsePos(angle, centerX, centerY, radiusX, radiusY float64) (float64, float64) {
	return centerX + math.Cos(angle)*radiusX, centerY + math.Sin(angle)*radiusY
}

// AngleToGridPos converts angle to grid coordinates on ellipse
func AngleToGridPos(angle float64, centerX, centerY int, radiusX, radiusY float64) (int, int) {
	cx, cy := (Point{X: centerX, Y: centerY}).Center()
	sin, cos := math.Sincos(angle)
	p := PointAt(cx+float64(cos*radiusX), cy+float64(sin*radiusY))
	return p.X, p.Y
}
