package physics

import (
	"math"
	"testing"

	"github.com/lixenwraith/vmath"
)

func TestIntegrateConstantVelocity(t *testing.T) {
	k := newKin(0, 0, 10, -4)
	gx, gy := Integrate(&k, 0.5)

	x, y := posOf(&k)
	if math.Abs(x-5) > 1e-6 || math.Abs(y+2) > 1e-6 {
		t.Fatalf("position = (%v,%v), want (5,-2)", x, y)
	}
	if gx != 5 || gy != -2 {
		t.Fatalf("grid = (%d,%d), want (5,-2)", gx, gy)
	}
	if vx, vy := velOf(&k); math.Abs(vx-10) > 1e-6 || math.Abs(vy+4) > 1e-6 {
		t.Fatalf("velocity changed without acceleration: (%v,%v)", vx, vy)
	}
}

func TestIntegrateSemiImplicitEuler(t *testing.T) {
	k := newKin(0, 0, 10, 0)
	k.AccelX = 2
	Integrate(&k, 1.0)

	// velocity updates before position: v = 12, p = 0 + 12*1
	if vx, _ := velOf(&k); math.Abs(vx-12) > 1e-6 {
		t.Fatalf("velocity = %v, want 12", vx)
	}
	if x, _ := posOf(&k); math.Abs(x-12) > 1e-6 {
		t.Fatalf("position = %v, want 12 (semi-implicit)", x)
	}
}

func TestApplyImpulse(t *testing.T) {
	k := newKin(0, 0, 3, 4)
	ApplyImpulse(&k, 1, 2)
	if vx, vy := velOf(&k); math.Abs(vx-4) > 1e-6 || math.Abs(vy-6) > 1e-6 {
		t.Fatalf("ApplyImpulse = (%v,%v), want (4,6)", vx, vy)
	}
}

func TestReflectBoundsX(t *testing.T) {
	k := kin{PreciseX: -0.5, VelX: -3}
	if !ReflectBoundsX(&k, 0, 9) {
		t.Fatal("left boundary not detected")
	}
	if x, _ := posOf(&k); math.Abs(x-0.5) > 1e-6 {
		t.Fatalf("clamped to %v, want cell center 0.5", x)
	}
	if vx, _ := velOf(&k); vx <= 0 {
		t.Fatalf("velocity not reflected: %v", vx)
	}

	k = kin{PreciseX: 10.2, VelX: 3}
	if !ReflectBoundsX(&k, 0, 9) {
		t.Fatal("right boundary not detected")
	}
	if x, _ := posOf(&k); math.Abs(x-9.5) > 1e-6 {
		t.Fatalf("clamped to %v, want cell center 9.5", x)
	}

	k = kin{PreciseX: 9.5}
	if ReflectBoundsX(&k, 0, 9) {
		t.Fatal("in-bounds position reported a reflection")
	}
}

func TestReflectBoundsY(t *testing.T) {
	k := kin{PreciseY: -0.1, VelY: -2}
	if !ReflectBoundsY(&k, 0, 7) {
		t.Fatal("top boundary not detected")
	}
	if _, y := posOf(&k); math.Abs(y-0.5) > 1e-6 {
		t.Fatalf("clamped to %v, want 0.5", y)
	}
}

func TestReflectBoundsCombined(t *testing.T) {
	k := kin{PreciseX: -1, PreciseY: 20}
	if !ReflectBounds(&k, 10, 10) {
		t.Fatal("corner overflow not detected")
	}
	x, y := posOf(&k)
	if math.Abs(x-0.5) > 1e-6 || math.Abs(y-9.5) > 1e-6 {
		t.Fatalf("clamped to (%v,%v), want (0.5,9.5)", x, y)
	}
}

// TestABodyFlungAnyDistanceLandsOnTheEdgeItPassed: past an int's range too, a bound
// and a bounce put a body on the edge cell on its side, a NaN on the first; a bounce
// takes its 20 sub-steps at any speed, and in a volume as many as its flat twin
func TestABodyFlungAnyDistanceLandsOnTheEdgeItPassed(t *testing.T) {
	wall := func(int, int) bool { return false }
	for _, v := range []float64{10, 3e9, 0x1p63, 1e300, math.Inf(1), -0.5, -3e9, -1e300, math.Inf(-1), math.NaN()} {
		edge := 0.5
		if v > 0 {
			edge = 9.5
		}
		at := vmath.Vec3{X: v, Y: v, Z: v}
		held, damped, bounced := kin{PreciseX: v, PreciseY: v}, kin{PreciseX: v, PreciseY: v}, kin{PreciseX: v, PreciseY: v}
		held3, bounced3 := Kinetic3D{Pos: at}, Kinetic3D{Pos: at}
		ReflectBounds(&held, 10, 10)
		ReflectBoundsDampedX(&damped, 0, 9, 0.5)
		ReflectBoundsDampedY(&damped, 0, 9, 0.5)
		box := vmath.Box{Width: 10, Height: 10, Depth: 10}
		ReflectBounds3D(&held3, box, 0.5)
		x, y, _ := IntegrateWithBounce(&bounced, tickDt, 0, 0, 0, 9, 0, 9, 0.5, wall)
		c, _ := IntegrateWithBounce3D(&bounced3, tickDt, vmath.Point3{}, box, 0.5, func(vmath.Point3) bool { return false })
		want, cell := vmath.Vec3{X: edge, Y: edge, Z: edge}, int(edge)
		for i, k := range []kin{held, damped, bounced} {
			if k.PreciseX != edge || k.PreciseY != edge {
				t.Errorf("body %d at %v lands on (%v,%v), want %v", i, v, k.PreciseX, k.PreciseY, edge)
			}
		}
		if held3.Pos != want || bounced3.Pos != want || x != cell || y != cell || c != (vmath.Point3{X: cell, Y: cell, Z: cell}) {
			t.Errorf("a body at %v lands on %v, %v, (%d,%d) and %v, want %v", v, held3.Pos, bounced3.Pos, x, y, c, edge)
		}

		if math.Abs(v) <= 1e3 || v != v {
			continue
		}
		for _, beside := range []float64{0, math.NaN()} {
			fast := kin{PreciseX: 5, PreciseY: 5, VelX: v, VelY: beside}
			fast3 := Kinetic3D{Pos: vmath.Vec3{X: 5, Y: 5, Z: 5}, Vel: vmath.Vec3{X: v, Y: beside}}
			_, _, s := IntegrateWithBounce(&fast, 1, 0, 0, 0, 9, 0, 9, 0.5, wall)
			_, s3 := IntegrateWithBounce3D(&fast3, 1, vmath.Point3{}, box, 0.5, func(vmath.Point3) bool { return false })
			if s.Steps != s3.Steps || beside == 0 && s.Steps != bounceMaxSteps {
				t.Errorf("at %v and %v cells a second a bounce takes %d and %d sub-steps, want %d of an infinity alone", v, beside, s.Steps, s3.Steps, bounceMaxSteps)
			}
		}
	}
}

func TestGridPosRoundTrip(t *testing.T) {
	var k kin
	SetGridPos(&k, 7, -3)
	if x, y := GridPos(&k); x != 7 || y != -3 {
		t.Fatalf("GridPos = (%d,%d), want (7,-3)", x, y)
	}
	// SetGridPos must land on the cell center, not the cell origin.
	if x, y := posOf(&k); math.Abs(x-7.5) > 1e-6 || math.Abs(y+2.5) > 1e-6 {
		t.Fatalf("precise = (%v,%v), want (7.5,-2.5)", x, y)
	}
}
