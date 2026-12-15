package vmath

import "math"

// Basis3 is three unit axes at right angles, X cross Y being Z, each in the
// world's axes: a body's attitude, a section of a path, or a viewer, whose X runs
// right, Y down and Z ahead as a cell's column, row and layer do. The zero value
// is no basis.
type Basis3 struct {
	X, Y, Z Vec3
}

// BasisAlong is the basis with Z along z and Y as near y as a right angle to Z
// allows: a viewer looking along z with y below. It is the zero Basis3 for a zero
// vector or a y within RoundingMargin, as a sine, of z's line.
// BasisAlong(b.Z, b.Y) squares a basis that many turns have rounded.
func BasisAlong(z, y Vec3) Basis3 {
	z = z.Normalize()
	x := y.Cross(z)
	if x.MagnitudeSq() <= RoundingMargin*RoundingMargin*y.MagnitudeSq() {
		return Basis3{}
	}
	x = x.Normalize()
	return Basis3{X: x, Y: z.Cross(x), Z: z}
}

// Local is v's parts along the basis's axes, a world vector seen from it; from a
// point, subtract where the basis stands first
func (b Basis3) Local(v Vec3) Vec3 {
	return Vec3{b.X.Dot(v), b.Y.Dot(v), b.Z.Dot(v)}
}

// World is the vector whose parts along the basis's axes are v's: Local undone
func (b Basis3) World(v Vec3) Vec3 {
	return Vec3{
		b.X.X*v.X + b.Y.X*v.Y + b.Z.X*v.Z,
		b.X.Y*v.X + b.Y.Y*v.Y + b.Z.Y*v.Z,
		b.X.Z*v.X + b.Y.Z*v.Y + b.Z.Z*v.Z,
	}
}

// TurnX turns the basis about its own X by the right hand, Y toward Z: a viewer
// looks up. The angle is exact, by math.Sincos, as TurnY's and TurnZ's are.
func (b Basis3) TurnX(angleRad float64) Basis3 {
	b.Y, b.Z = turn(b.Y, b.Z, angleRad)
	return b
}

// TurnY turns the basis about its own Y, Z toward X: a viewer looks right
func (b Basis3) TurnY(angleRad float64) Basis3 {
	b.Z, b.X = turn(b.Z, b.X, angleRad)
	return b
}

// TurnZ turns the basis about its own Z, X toward Y: a viewer rolls clockwise
func (b Basis3) TurnZ(angleRad float64) Basis3 {
	b.X, b.Y = turn(b.X, b.Y, angleRad)
	return b
}

// turn turns a toward b, and b away from a, in the plane the two span
func turn(a, b Vec3, angleRad float64) (Vec3, Vec3) {
	sin, cos := math.Sincos(angleRad)
	return Vec3{a.X*cos + b.X*sin, a.Y*cos + b.Y*sin, a.Z*cos + b.Z*sin},
		Vec3{b.X*cos - a.X*sin, b.Y*cos - a.Y*sin, b.Z*cos - a.Z*sin}
}

// FocalLength is how far ahead of an eye a screen stands for a view fovRad wide to
// span extent across it: Perspective's focal, in extent's units
func FocalLength(fovRad, extent float64) float64 {
	return extent / (2 * math.Tan(fovRad/2))
}
