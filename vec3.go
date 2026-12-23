package vmath

import (
	"math"
)

// Vec3 is a float64 3D vector for physics-heavy calculations.
type Vec3 struct {
	X, Y, Z float64
}

// Add returns v + w
func (v Vec3) Add(w Vec3) Vec3 {
	return Vec3{v.X + w.X, v.Y + w.Y, v.Z + w.Z}
}

// Sub returns v - w
func (v Vec3) Sub(w Vec3) Vec3 {
	return Vec3{v.X - w.X, v.Y - w.Y, v.Z - w.Z}
}

// Scale returns v times s
func (v Vec3) Scale(s float64) Vec3 {
	return Vec3{v.X * s, v.Y * s, v.Z * s}
}

// MagnitudeSq returns the squared length, with no square root
func (v Vec3) MagnitudeSq() float64 {
	return float64(v.X*v.X) + float64(v.Y*v.Y) + float64(v.Z*v.Z)
}

// Magnitude returns the length
func (v Vec3) Magnitude() float64 {
	return math.Sqrt(v.MagnitudeSq())
}

// Normalize returns v at unit length, the zero vector for zero
func (v Vec3) Normalize() Vec3 {
	mag := v.Magnitude()
	if mag == 0 {
		return Vec3{}
	}
	inv := 1.0 / mag
	return Vec3{v.X * inv, v.Y * inv, v.Z * inv}
}

// Dot returns the dot product
func (v Vec3) Dot(w Vec3) float64 {
	return v.X*w.X + v.Y*w.Y + v.Z*w.Z
}

// Cross returns the cross product: perpendicular to both by the right hand, its
// length the area they span, so x cross y is z
func (v Vec3) Cross(w Vec3) Vec3 {
	return Vec3{v.Y*w.Z - v.Z*w.Y, v.Z*w.X - v.X*w.Z, v.X*w.Y - v.Y*w.X}
}

// Lerp is v at t = 0 and, up to rounding, w at t = 1
func (v Vec3) Lerp(w Vec3, t float64) Vec3 {
	return Vec3{v.X + (w.X-v.X)*t, v.Y + (w.Y-v.Y)*t, v.Z + (w.Z-v.Z)*t}
}

// Reflect returns v reflected off a surface with the given unit normal
func (v Vec3) Reflect(normal Vec3) Vec3 {
	d := 2.0 * v.Dot(normal)
	return Vec3{v.X - d*normal.X, v.Y - d*normal.Y, v.Z - d*normal.Z}
}

// Rotate turns v about a unit axis by angle in radians, by the right hand:
// about z it turns the plane as RotateVector does
func (v Vec3) Rotate(axis Vec3, angleRad float64) Vec3 {
	i := lutIndex(angleRad)
	cos, sin := CosLUT[i], SinLUT[i]
	c := axis.Cross(v)
	k := axis.Dot(v) * (1.0 - cos)
	return Vec3{v.X*cos + c.X*sin + axis.X*k, v.Y*cos + c.Y*sin + axis.Y*k, v.Z*cos + c.Z*sin + axis.Z*k}
}

// RotateSinCos is Rotate by an angle given as its sine and cosine: exact with
// math.Sincos's, where the table snaps an angle to a 1,024th of a turn, and one
// pair turns many vectors
func (v Vec3) RotateSinCos(axis Vec3, sin, cos float64) Vec3 {
	c := axis.Cross(v)
	k := axis.Dot(v) * (1.0 - cos)
	return Vec3{v.X*cos + c.X*sin + axis.X*k, v.Y*cos + c.Y*sin + axis.Y*k, v.Z*cos + c.Z*sin + axis.Z*k}
}

// ClampMagnitude scales v down to maxMag if it is longer
func (v Vec3) ClampMagnitude(maxMag float64) Vec3 {
	if v.MagnitudeSq() <= maxMag*maxMag {
		return v
	}
	return v.Normalize().Scale(maxMag)
}

// DampDt applies frame-rate independent damping: v * factor^dt
// Linear approximation v * (1 - (1-factor)*dt), valid for dt << 1 second
func (v Vec3) DampDt(factor, dt float64) Vec3 {
	decay := Clamp(1.0-(1.0-factor)*dt, 0.0, 1.0)
	return Vec3{v.X * decay, v.Y * decay, v.Z * decay}
}

// Perspective is where v, in a viewer's axes with Z ahead, lands on a screen focal
// ahead of the eye: its X and Y over its Z, times focal, with nothing at or behind
// the eye seen. The ray back through that spot is Basis3.World of {x, y, focal}.
func (v Vec3) Perspective(focal float64) (x, y float64, ok bool) {
	if !(v.Z > 0) {
		return 0, 0, false
	}
	s := focal / v.Z
	return v.X * s, v.Y * s, true
}
