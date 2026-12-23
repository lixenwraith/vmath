package physics

import (
	"math"

	"github.com/lixenwraith/vmath"
)

// OrbitalVelocity returns tangential velocity for circular orbit: v = sqrt(a * r)
func OrbitalVelocity(attraction, radius float64) float64 {
	v := attraction * radius
	if v <= 0 {
		return 0
	}
	return math.Sqrt(v)
}

// OrbitalInsert returns velocity vector for circular orbit insertion
// dx, dy: position relative to center; counterClockwise: orbit direction, y down
func OrbitalInsert(dx, dy, attraction float64, counterClockwise bool) (vx, vy float64) {
	radius := vmath.Magnitude(dx, dy)
	if radius == 0 {
		return 0, 0
	}

	speed := OrbitalVelocity(attraction, radius)

	// Tangent is perpendicular to radius
	tx, ty := vmath.Perpendicular(dx, dy)
	tx, ty = vmath.Normalize2D(tx, ty)

	if counterClockwise {
		tx, ty = -tx, -ty
	}

	return tx * speed, ty * speed
}

// OrbitalAttraction returns linear acceleration toward center for orbital motion
func OrbitalAttraction(dx, dy, attraction float64) (ax, ay float64) {
	if dx == 0 && dy == 0 {
		return 0, 0
	}
	dirX, dirY := vmath.Normalize2D(-dx, -dy) // toward center
	return dirX * attraction, dirY * attraction
}

// OrbitalDamp applies damping to circularize an elliptical orbit
// damping: factor per second (1.0 = full damp); returns velocity trending toward circular
func OrbitalDamp(vx, vy, dx, dy, damping, dt float64) (nvx, nvy float64) {
	distSq := dx*dx + dy*dy
	if distSq == 0 {
		return vx, vy
	}

	invDist := 1.0 / math.Sqrt(distSq)
	rx, ry := dx*invDist, dy*invDist

	// Radial component of velocity
	radialSpeed := vx*rx + vy*ry

	dampFactor := 1.0 - damping*dt
	if dampFactor < 0 {
		dampFactor = 0
	}

	deltaRadial := radialSpeed*dampFactor - radialSpeed
	return vx + deltaRadial*rx, vy + deltaRadial*ry
}

// OrbitalEquilibrium returns acceleration toward target orbit radius
// Positive when outside target (pull in), negative when inside (push out)
func OrbitalEquilibrium(dx, dy, targetRadius, stiffness float64) (ax, ay float64) {
	dist := vmath.Magnitude(dx, dy)
	if dist == 0 {
		// At center, push outward in an arbitrary direction
		return stiffness, 0
	}

	forceMag := (dist - targetRadius) * stiffness

	dirX := -dx / dist
	dirY := -dy / dist

	return dirX * forceMag, dirY * forceMag
}

// OrbitalInsert3D returns the velocity for circular orbit insertion at d from
// the center, turning about axis by the right hand: about z as OrbitalInsert
// with counterClockwise false. Zero where d is, or lies along the axis, where what is
// left of the cross product is rounding.
func OrbitalInsert3D(d, axis vmath.Vec3, attraction float64) vmath.Vec3 {
	tangent := axis.Cross(d)
	size := func(v vmath.Vec3) float64 { return math.Abs(v.X) + math.Abs(v.Y) + math.Abs(v.Z) }
	if residue(tangent, size(axis)*size(d)) {
		return vmath.Vec3{}
	}
	return tangent.Normalize().Scale(OrbitalVelocity(attraction, d.Magnitude()))
}

// OrbitalAttraction3D returns linear acceleration toward center for orbital motion
func OrbitalAttraction3D(d vmath.Vec3, attraction float64) vmath.Vec3 {
	return d.Scale(-1).Normalize().Scale(attraction)
}

// OrbitalDamp3D applies damping to circularize an elliptical orbit: the radial
// part of v shrinks by damping a second
func OrbitalDamp3D(v, d vmath.Vec3, damping, dt float64) vmath.Vec3 {
	radial := d.Normalize()
	radialSpeed := v.Dot(radial)
	return v.Add(radial.Scale(radialSpeed*max(1.0-damping*dt, 0) - radialSpeed))
}

// OrbitalEquilibrium3D returns acceleration toward the target orbit radius:
// inward outside it, outward inside, and along x at the center
func OrbitalEquilibrium3D(d vmath.Vec3, targetRadius, stiffness float64) vmath.Vec3 {
	dist := d.Magnitude()
	if dist == 0 {
		return vmath.Vec3{X: stiffness}
	}
	return d.Scale(-(dist - targetRadius) * stiffness / dist)
}
