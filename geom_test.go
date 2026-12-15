package vmath

import (
	"math"
	"testing"
)

func TestNormalize2DUnitMagnitude(t *testing.T) {
	rng := NewFastRand(3)
	for range 20_000 {
		x := float64(signedRand(rng, 1<<33))
		y := float64(signedRand(rng, 1<<33))
		nx, ny := Normalize2D(x, y)
		if x == 0 && y == 0 {
			if nx != 0 || ny != 0 {
				t.Fatalf("zero vector normalized to (%v,%v)", nx, ny)
			}
			continue
		}
		if got := Magnitude(nx, ny); math.Abs(got-1.0) > 1e-12 {
			t.Fatalf("normalized magnitude = %v", got)
		}
	}
}

func TestVec2Geometry(t *testing.T) {
	x, y := 30.0, 40.0
	cx, cy := ClampMagnitude(x, y, 5.0)
	if got := Magnitude(cx, cy); math.Abs(got-5.0) > 1e-12 {
		t.Errorf("clamped magnitude = %v, want 5", got)
	}

	px, py := Perpendicular(x, y)
	if got := DotProduct(x, y, px, py); got != 0.0 {
		t.Errorf("perpendicular dot = %v, want 0", got)
	}

	rx, ry := RotateVector(7.5, 0, math.Pi/3)
	if got := Magnitude(rx, ry); math.Abs(got-7.5) > 0.05 {
		t.Errorf("rotation changed magnitude to %v", got)
	}

	rfx, rfy := Reflect(3, -5, 0, 1)
	if rfx != 3 || rfy != 5 {
		t.Errorf("Reflect = (%v,%v), want (3,5)", rfx, rfy)
	}
}

func TestVec3Operations(t *testing.T) {
	a := Vec3{X: 3, Y: -4, Z: 12} // magnitude 13
	b := Vec3{X: -1.5, Y: 2, Z: 0.25}

	if got, want := a.Dot(b), -9.5; math.Abs(got-want) > 1e-12 {
		t.Errorf("Dot = %g, want %g", got, want)
	}
	if got := a.ClampMagnitude(5).Magnitude(); math.Abs(got-5) > 1e-12 {
		t.Errorf("ClampMagnitude magnitude = %g, want 5", got)
	}
	if got := a.ClampMagnitude(100); got != a {
		t.Errorf("under-limit clamp = %v, want %v", got, a)
	}
	if got := a.Scale(0.25); got != (Vec3{0.75, -1, 3}) {
		t.Errorf("Scale = %v", got)
	}

	// over-decay must clamp at zero, not invert
	if d := a.DampDt(0, 10); d != (Vec3{}) {
		t.Errorf("DampDt over-decay = %v, want zero", d)
	}

}

// TestVec3TurnsAndMirrorsAboutAnAxis: a cross product stands square to both by the
// right hand; a turn about an axis keeps a vector's length and its part along the
// axis and undoes by the opposite turn, to the table's step by an angle and
// exactly by its sine and cosine; a mirror flips the part along the normal.
func TestVec3TurnsAndMirrorsAboutAnAxis(t *testing.T) {
	if got := (Vec3{X: 1}).Cross(Vec3{Y: 1}); got != (Vec3{Z: 1}) {
		t.Fatalf("x cross y = %v, want z", got)
	}
	if got := (Vec3{-3, 0, 8}).Lerp(Vec3{11, 4, -8}, 0.25); got != (Vec3{0.5, 1, 4}) {
		t.Fatalf("Lerp a quarter along = %v", got)
	}
	rng := NewFastRand(0x7a)
	vec := func() Vec3 {
		return Vec3{rng.Float64()*20 - 10, rng.Float64()*20 - 10, rng.Float64()*20 - 10}
	}
	for range 5000 {
		v, w, axis := vec(), vec(), vec().Normalize()
		c := v.Cross(w)
		if math.Abs(c.Dot(v)) > 1e-9 || math.Abs(c.Dot(w)) > 1e-9 || !nearV3(w.Cross(v), c.Scale(-1)) {
			t.Fatalf("%v cross %v = %v, not square to both or not antisymmetric", v, w, c)
		}
		angle := rng.Float64()*2*TwoPi - TwoPi
		r := v.Rotate(axis, angle)
		// The tables step a 1024th of a turn, so a turn is exact to that step's sine
		if math.Abs(r.Magnitude()-v.Magnitude()) > 0.01*v.Magnitude() || math.Abs(r.Dot(axis)-v.Dot(axis)) > 0.01*v.Magnitude() {
			t.Fatalf("%v turned %v about %v is %v", v, angle, axis, r)
		}
		if back := r.Rotate(axis, -angle); back.Sub(v).Magnitude() > 0.02*v.Magnitude() {
			t.Fatalf("%v turned %v about %v and back is %v", v, angle, axis, back)
		}
		sin, cos := math.Sincos(angle)
		e := v.RotateSinCos(axis, sin, cos)
		if math.Abs(e.Magnitude()-v.Magnitude()) > 1e-9 || math.Abs(e.Dot(axis)-v.Dot(axis)) > 1e-9 ||
			!nearV3(e.RotateSinCos(axis, -sin, cos), v) || !nearV3(v.RotateSinCos(axis, Sin(angle), Cos(angle)), r) {
			t.Fatalf("%v turned %v about %v by its sine and cosine is %v, by the table's %v", v, angle, axis, e, r)
		}
		m := v.Reflect(axis)
		if math.Abs(m.Dot(axis)+v.Dot(axis)) > 1e-9 || m.Reflect(axis).Sub(v).Magnitude() > 1e-9 {
			t.Fatalf("%v mirrored in %v is %v", v, axis, m)
		}
	}
}

// nearV3 reports two vectors equal to a part in 1e9 an axis, which leaves a form
// through a volume its own order of operations
func nearV3(a, b Vec3) bool {
	near := func(a, b float64) bool {
		return math.Abs(a-b) <= 1e-9*math.Max(1, math.Max(math.Abs(a), math.Abs(b)))
	}
	return near(a.X, b.X) && near(a.Y, b.Y) && near(a.Z, b.Z)
}

// TestABasisIsThreeSquareAxesThatTurnAboutThemselves: BasisAlong's axes are unit,
// square and right-handed, Z along its first vector and Y on its second's side;
// Local and World undo each other; a turn about an axis keeps it and turns the
// other two by the angle, a thousand small turns as one; and no basis stands on a
// zero vector or on two in a line.
func TestABasisIsThreeSquareAxesThatTurnAboutThemselves(t *testing.T) {
	rng := NewFastRand(0xb5)
	vec := func() Vec3 {
		return Vec3{rng.Float64()*20 - 10, rng.Float64()*20 - 10, rng.Float64()*20 - 10}
	}
	square := func(b Basis3) bool {
		return math.Abs(b.Z.Magnitude()-1) <= 1e-9 && nearV3(b.X.Cross(b.Y), b.Z) && nearV3(b.Y.Cross(b.Z), b.X)
	}
	for range 2000 {
		z, y, v := vec(), vec(), vec()
		b := BasisAlong(z, y)
		if !square(b) || !nearV3(b.Z, z.Normalize()) || b.Y.Dot(y) <= 0 || math.Abs(b.X.Dot(y)) > 1e-9 {
			t.Fatalf("the basis along %v with %v below is %+v", z, y, b)
		}
		if !nearV3(b.World(b.Local(v)), v) || !nearV3(b.Local(b.World(v)), v) || !nearV3(b.World(Vec3{Z: 1}), b.Z) {
			t.Fatalf("%v through %+v and back is %v, and from it %v", v, b, b.World(b.Local(v)), b.Local(b.World(v)))
		}
		angle := rng.Float64()*2*TwoPi - TwoPi
		sin, cos := math.Sincos(angle)
		tx, ty, tz := b.TurnX(angle), b.TurnY(angle), b.TurnZ(angle)
		if tx.X != b.X || !nearV3(b.Local(tx.Y), Vec3{Y: cos, Z: sin}) || !square(tx) ||
			ty.Y != b.Y || !nearV3(b.Local(ty.Z), Vec3{Z: cos, X: sin}) || !square(ty) ||
			tz.Z != b.Z || !nearV3(b.Local(tz.X), Vec3{X: cos, Y: sin}) || !square(tz) {
			t.Fatalf("%+v turned %v about its axes is %+v, %+v and %+v", b, angle, tx, ty, tz)
		}
		step := b
		for range 1000 {
			step = step.TurnY(angle / 1000).TurnX(0.001).TurnX(-0.001)
		}
		if !nearV3(step.X, ty.X) || !nearV3(step.Y, ty.Y) || !nearV3(step.Z, ty.Z) || BasisAlong(step.Z, step.Y) == (Basis3{}) {
			t.Fatalf("%+v turned %v in a thousand steps is %+v, at once %+v", b, angle, step, ty)
		}
	}
	for _, b := range []Basis3{BasisAlong(Vec3{}, Vec3{Y: 1}), BasisAlong(Vec3{Z: 1}, Vec3{}),
		BasisAlong(Vec3{1, 2, 3}, Vec3{-2, -4, -6}), BasisAlong(Vec3{1, 2, 3}, Vec3{1, 2, 3 + 1e-10})} {
		if b != (Basis3{}) {
			t.Fatalf("a basis stands on nothing or on one line: %+v", b)
		}
	}
	if b := BasisAlong(Vec3{Z: 5}, Vec3{Y: 2, Z: 7}); b != (Basis3{X: Vec3{X: 1}, Y: Vec3{Y: 1}, Z: Vec3{Z: 1}}) {
		t.Fatalf("the basis along +z with +y below is %+v, not the world's axes", b)
	}
}

// TestPerspectiveDividesByDepth: a point lands at its X and Y over its Z, times
// the focal length; the ray back through that spot passes through the point; a
// view's edge lands half its extent out; nothing at or behind the eye lands.
func TestPerspectiveDividesByDepth(t *testing.T) {
	focal := FocalLength(DegToRad(90), 80)
	if x, _, ok := (Vec3{X: 7, Z: 7}).Perspective(focal); !ok || math.Abs(x-40) > 1e-9 {
		t.Fatalf("the edge of a view 80 across lands %v out, want 40", x)
	}
	view, eye := BasisAlong(Vec3{1, 2, 3}, Vec3{Y: 1}).TurnZ(0.3), Vec3{4, -2, 7}
	p := eye.Add(view.World(Vec3{3, -1.5, 6}))
	x, y, ok := view.Local(p.Sub(eye)).Perspective(focal)
	if !ok || math.Abs(x-20) > 1e-9 || math.Abs(y+10) > 1e-9 {
		t.Fatalf("a point (3, -1.5) across and 6 ahead lands at (%v, %v), want (20, -10)", x, y)
	}
	if ray := view.World(Vec3{x, y, focal}); ray.Cross(p.Sub(eye)).Magnitude() > 1e-9 || ray.Dot(p.Sub(eye)) <= 0 {
		t.Fatalf("the ray %v through (%v, %v) misses the point %v ahead", ray, x, y, p.Sub(eye))
	}
	for _, z := range []float64{0, math.Copysign(0, -1), -3, math.NaN()} {
		if x, y, ok := (Vec3{1, 1, z}).Perspective(focal); ok || x != 0 || y != 0 {
			t.Fatalf("a point %v ahead lands at (%v, %v)", z, x, y)
		}
	}
}

// TestThreeAxesInOnePlaneAreTwo: a vector with no depth turns about z, mirrors
// in a flat normal and lies in an ellipsoid as its two parts do in the plane.
func TestThreeAxesInOnePlaneAreTwo(t *testing.T) {
	rng := NewFastRand(0x2d)
	for range 5000 {
		x, y := rng.Float64()*40-20, rng.Float64()*40-20
		angle := rng.Float64()*2*TwoPi - TwoPi
		rx, ry := RotateVector(x, y, angle)
		if got := (Vec3{X: x, Y: y}).Rotate(Vec3{Z: 1}, angle); !nearV3(got, Vec3{X: rx, Y: ry}) || got.Z != 0 {
			t.Fatalf("(%v, %v) turned %v about z is %v, the plane's (%v, %v)", x, y, angle, got, rx, ry)
		}
		nx, ny := Normalize2D(rng.Float64()*2-1, rng.Float64()*2-1)
		mx, my := Reflect(x, y, nx, ny)
		if got := (Vec3{X: x, Y: y}).Reflect(Vec3{X: nx, Y: ny}); !nearV3(got, Vec3{X: mx, Y: my}) || got.Z != 0 {
			t.Fatalf("(%v, %v) mirrored in (%v, %v) is %v, the plane's (%v, %v)", x, y, nx, ny, got, mx, my)
		}
		radiusX, radiusY := rng.Float64()*12, rng.Float64()*12
		invX, invY := EllipseInvRadiiSq(radiusX, radiusY)
		inv := EllipsoidInvRadiiSq(radiusX, radiusY, rng.Float64()*12)
		if !nearV3(Vec3{X: EllipsoidDistSq(Vec3{X: x, Y: y}, inv)}, Vec3{X: EllipseDistSq(x, y, invX, invY)}) {
			t.Fatalf("(%v, %v) lies %v into the ellipsoid and %v into its ellipse", x, y,
				EllipsoidDistSq(Vec3{X: x, Y: y}, inv), EllipseDistSq(x, y, invX, invY))
		}
		px, py, cx, cy := rng.Intn(40), rng.Intn(40), rng.Intn(40), rng.Intn(40)
		if EllipsoidContainsPoint(Point3{X: px, Y: py, Z: 3}, Point3{X: cx, Y: cy, Z: 3}, inv) != EllipseContainsPoint(px, py, cx, cy, invX, invY) {
			t.Fatalf("cell (%d, %d) around (%d, %d) parts the ellipsoid from its ellipse", px, py, cx, cy)
		}
	}
	inv := EllipsoidInvRadiiSq(4, 2, 3)
	if !EllipsoidContains(Vec3{Z: 3}, inv) || EllipsoidContains(Vec3{Z: 3.01}, inv) || EllipsoidContains(Vec3{X: 3, Y: 1.5, Z: 2}, inv) {
		t.Fatal("an ellipsoid ends on its depth radius, and a corner of its box lies outside")
	}
}

func TestEllipseContainsPointSymmetric(t *testing.T) {
	fInvRx, fInvRy := EllipseInvRadiiSq(4, 2)
	const cx, cy = 20, 20
	for dy := -4; dy <= 4; dy++ {
		for dx := -6; dx <= 6; dx++ {
			a := EllipseContainsPoint(cx+dx, cy+dy, cx, cy, fInvRx, fInvRy)
			b := EllipseContainsPoint(cx-dx, cy-dy, cx, cy, fInvRx, fInvRy)
			if a != b {
				t.Fatalf("offset (%d,%d): asymmetric %v vs %v", dx, dy, a, b)
			}
		}
	}
}

func TestEllipseGeometry(t *testing.T) {
	invRx, invRy := EllipseInvRadiiSq(4, 2)
	if !EllipseContains(4, 0, invRx, invRy) {
		t.Error("point on horizontal semi-axis must be contained")
	}
	if EllipseContains(4, 0.1, invRx, invRy) {
		t.Error("point beyond ellipse boundary must be excluded")
	}
	if got := EllipseAlpha(0, 0, invRx, invRy, 0.8); got != 0 {
		t.Errorf("center alpha = %v, want 0", got)
	}
	if got := EllipseAlpha(99, 0, invRx, invRy, 0.8); got != 0 {
		t.Errorf("outside alpha = %v, want 0", got)
	}

	if !CircleContains(3, 0, 9) || CircleContains(3, 0.1, 9) {
		t.Error("circle containment boundary")
	}
}

// TestAspectScalesVerticalExtents: the reference aspect leaves authored geometry
// exactly as written, and a square cell doubles every vertical extent of it while
// a vertical distance already reads as circular.
func TestAspectScalesVerticalExtents(t *testing.T) {
	for _, y := range []float64{0, 1, 2.5, -3.75, 100} {
		if RefAspect.Y(y) != y || RefAspect.Circular(y) != 2*y || RefAspect.FromCircular(2*y) != y {
			t.Fatalf("reference aspect moved %v", y)
		}
	}
	square := Aspect(1)
	if square.Y(2.5) != 5 || square.YInt(3) != 6 || square.Circular(4) != 4 || square.FromCircular(4) != 4 {
		t.Fatal("a square cell must double an authored Y and leave a distance as it is")
	}
}

func TestFindUnblockedArcsUniform(t *testing.T) {
	free := make([]bool, EllipseSampleCount)
	segments := FindUnblockedArcs(free)
	if !IsFullCircle(segments) {
		t.Fatalf("all-free must be a full circle, got %v", segments)
	}
	if math.Abs(TotalArcLength(segments)-TwoPi) > 1e-12 {
		t.Fatalf("full-circle length = %v, want %v", TotalArcLength(segments), TwoPi)
	}

	blocked := make([]bool, EllipseSampleCount)
	for i := range blocked {
		blocked[i] = true
	}
	if got := FindUnblockedArcs(blocked); got != nil {
		t.Fatalf("all-blocked must be nil, got %v", got)
	}
}

func TestDistributeAnglesWithinSegments(t *testing.T) {
	// Over the whole orbit they stand evenly, the first half a spacing in
	for i, angle := range DistributeAngles(FindUnblockedArcs(make([]bool, EllipseSampleCount)), 4) {
		if want := TwoPi/8 + float64(i)*TwoPi/4; math.Abs(angle-want) > 1e-12 {
			t.Fatalf("angle %d of four round the orbit = %v, want %v", i, angle, want)
		}
	}
	blocked := make([]bool, EllipseSampleCount)
	for i := range blocked {
		blocked[i] = i%3 == 0
	}
	segments := FindUnblockedArcs(blocked)
	for _, angle := range DistributeAngles(segments, 32) {
		if angle < 0 || angle >= TwoPi {
			t.Fatalf("angle %v out of range", angle)
		}
		inside := false
		for _, segment := range segments {
			if NormalizeAngle(angle-segment.StartAngle) <= segment.Length+1e-12 {
				inside = true
				break
			}
		}
		if !inside {
			t.Fatalf("angle %v outside segments %v", angle, segments)
		}
	}
}

func TestAngleDiffRangeAndAntisymmetry(t *testing.T) {
	rng := NewFastRand(15)
	for range 20_000 {
		a := rng.Float64() * TwoPi
		b := rng.Float64() * TwoPi
		d := AngleDiff(a, b)
		if d < -math.Pi || d > math.Pi {
			t.Fatalf("AngleDiff(%v,%v) = %v", a, b, d)
		}
		if reverse := AngleDiff(b, a); math.Abs(reverse+d) > 1e-12 {
			t.Fatalf("AngleDiff not antisymmetric: %v vs %v", d, reverse)
		}
	}
}
