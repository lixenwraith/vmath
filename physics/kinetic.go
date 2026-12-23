// Package physics moves float64 point masses in cells, flat (Kinetic) and
// through a volume (Kinetic3D): semi-implicit Euler integration, bounds and swept
// wall bounces, drag, steering and homing, collision impulses from a profile, and
// orbits; n-body gravity and contact on vmath.Vec3. Walls and random streams come
// from the caller.
package physics

import (
	"math"

	"github.com/lixenwraith/vmath"
)

// Kinetic is a 2D point-mass state in float64.
// Position is a sub-cell coordinate in cells; grid cells are vmath.Point.
type Kinetic struct {
	// PreciseX and PreciseY are sub-cell coordinates (cells)
	PreciseX, PreciseY float64
	// VelX and VelY are velocity in cells per second
	VelX, VelY float64
	// AccelX and AccelY are acceleration in cells per second squared
	AccelX, AccelY float64
}

// Integrate performs physics integration: v = v + a*dt; p = p + v*dt. Each product
// rounds before it adds, so a body on a cell's edge is in one cell on every target.
func Integrate(k *Kinetic, dt float64) (x, y int) {
	k.VelX += float64(k.AccelX * dt)
	k.VelY += float64(k.AccelY * dt)
	k.PreciseX += float64(k.VelX * dt)
	k.PreciseY += float64(k.VelY * dt)
	p := vmath.PointAt(k.PreciseX, k.PreciseY)
	return p.X, p.Y
}

// ApplyImpulse adds velocity delta (momentum transfer)
func ApplyImpulse(k *Kinetic, vx, vy float64) {
	k.VelX += vx
	k.VelY += vy
}

// edgeCell is the edge of the cells lo..hi that a coordinate outside them has passed,
// by any distance, a NaN the first. It compares floats, as past an int's range the
// coordinate's own cell converts to some other.
func edgeCell(v float64, lo, hi int) int {
	if v >= float64(lo) {
		return hi
	}
	return lo
}

// reflectCell is one axis of a bounds reflection over the cells lo..hi, both
// inclusive: a coordinate past either lands on the center of the edge cell it
// passed, its velocity flipped, and it returns true
func reflectCell(pos, vel *float64, lo, hi int) bool {
	if *pos >= float64(lo) && *pos < float64(hi)+1 {
		return false
	}
	*pos = float64(edgeCell(*pos, lo, hi)) + vmath.CellCenter
	*vel = -*vel
	return true
}

// ReflectBoundsX handles horizontal boundary collision over the cells minX..maxX,
// both inclusive, returns true if reflection occurred: a position past either is
// clamped to the center of the edge cell it passed
func ReflectBoundsX(k *Kinetic, minX, maxX int) bool {
	return reflectCell(&k.PreciseX, &k.VelX, minX, maxX)
}

// ReflectBoundsY handles vertical boundary collision over the cells minY..maxY,
// both inclusive, returns true if reflection occurred
func ReflectBoundsY(k *Kinetic, minY, maxY int) bool {
	return reflectCell(&k.PreciseY, &k.VelY, minY, maxY)
}

// ReflectBounds handles both axis boundary collisions over a width×height grid,
// returns true if any reflection occurred
func ReflectBounds(k *Kinetic, width, height int) bool {
	rx := ReflectBoundsX(k, 0, width-1)
	ry := ReflectBoundsY(k, 0, height-1)
	return rx || ry
}

// GridPos returns current integer grid position
func GridPos(k *Kinetic) (x, y int) {
	p := vmath.PointAt(k.PreciseX, k.PreciseY)
	return p.X, p.Y
}

// SetGridPos sets precise position from integer grid coordinates (centered)
func SetGridPos(k *Kinetic, x, y int) {
	k.PreciseX, k.PreciseY = vmath.Point{X: x, Y: y}.Center()
}

// Kinetic3D is Kinetic in a volume: a point mass's position in cells, velocity in
// cells per second and acceleration in cells per second squared. Its cell is
// vmath.PointAt3(k.Pos) and a cell's center p.Center(); what is one vector
// expression has no function here: an impulse is k.Vel.Add, a speed cap
// k.Vel.ClampMagnitude.
type Kinetic3D struct {
	Pos, Vel, Accel vmath.Vec3
}

// residue reports whether v is what rounding leaves where parts of a size cancel. It
// and its callers square nothing: a sum of squares shared with what follows moves its
// last bit where a multiply fuses into an add.
func residue(v vmath.Vec3, size float64) bool {
	margin := vmath.RoundingMargin * size
	return math.Abs(v.X) <= margin && math.Abs(v.Y) <= margin && math.Abs(v.Z) <= margin
}

// advance3D is v after dt at rate a, its products rounded as Integrate's are
func advance3D(v, a vmath.Vec3, dt float64) vmath.Vec3 {
	return vmath.Vec3{X: v.X + float64(a.X*dt), Y: v.Y + float64(a.Y*dt), Z: v.Z + float64(a.Z*dt)}
}

// Integrate3D performs physics integration: v = v + a*dt; p = p + v*dt
func Integrate3D(k *Kinetic3D, dt float64) vmath.Point3 {
	k.Vel = advance3D(k.Vel, k.Accel, dt)
	return IntegratePosition3D(k, dt)
}

// ReflectBounds3D handles boundary collision on each axis over a box of cells,
// the reflected velocity scaled by restitution, returns true if any reflected
func ReflectBounds3D(k *Kinetic3D, bounds vmath.Box, restitution float64) bool {
	rx := reflectCell(&k.Pos.X, &k.Vel.X, bounds.X, bounds.X+bounds.Width-1)
	ry := reflectCell(&k.Pos.Y, &k.Vel.Y, bounds.Y, bounds.Y+bounds.Height-1)
	rz := reflectCell(&k.Pos.Z, &k.Vel.Z, bounds.Z, bounds.Z+bounds.Depth-1)
	if rx {
		k.Vel.X *= restitution
	}
	if ry {
		k.Vel.Y *= restitution
	}
	if rz {
		k.Vel.Z *= restitution
	}
	return rx || ry || rz
}
