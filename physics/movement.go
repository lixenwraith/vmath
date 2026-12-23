package physics

import (
	"math"

	"github.com/lixenwraith/vmath"
)

// WallQueryFunc returns true if the footprint at the given top-left coordinates is blocked
type WallQueryFunc func(topLeftX, topLeftY int) bool

// bounceStepLimit is the per-sub-step distance cap (cells) that prevents tunneling
const bounceStepLimit = 0.45

// bounceMaxSteps caps sub-stepping cost at extreme velocities
const bounceMaxSteps = 20

// BounceStats describes the work and resolved contacts from one integration.
type BounceStats struct {
	Steps               int
	WallCollisions      int
	BoundaryReflections int
}

// Hit reports whether any wall or boundary contact was resolved.
func (s BounceStats) Hit() bool { return s.WallCollisions != 0 || s.BoundaryReflections != 0 }

// IntegrateWithBounce integrates k over dt seconds in sub-steps, bouncing off its
// bounds and off walls. headerOffset runs from the top-left of the collision box
// checkWall is asked about to the position's cell; the bounds are the first and last
// cells, both inclusive, it may hold, short of an int's own ends; restitution is the
// speed a bounce keeps (1 elastic, 0 sticky). Returns the cell and the contacts.
func IntegrateWithBounce(
	k *Kinetic,
	dt float64,
	headerOffsetX, headerOffsetY int,
	boundMinX, boundMaxX int,
	boundMinY, boundMaxY int,
	restitution float64,
	checkWall WallQueryFunc,
) (int, int, BounceStats) {
	// Match Integrate's semi-implicit Euler ordering. Acceleration is applied
	// once for the whole tick before swept step sizing; applying it inside each
	// sub-step would make the result depend on collision/tunneling work.
	k.VelX += float64(k.AccelX * dt)
	k.VelY += float64(k.AccelY * dt)

	// Most ticks take one step, and are spared the count
	steps, dtStep := 1, dt
	if dx, dy := math.Abs(k.VelX*dt), math.Abs(k.VelY*dt); dx > bounceStepLimit || dy > bounceStepLimit {
		steps, dtStep = bounceSteps(max(dx, dy), dt)
	}
	stats := BounceStats{Steps: steps}

	// An axis moves, then reflects off its bounds or steps back from a wall; the
	// cell is kept across the moves, so each floors one coordinate. checkWall may
	// read k or write it: the move is in k before the call, the speed read after it
	x, y := GridPos(k)
	move := func(pos, vel *float64, at *int, lo, hi int) {
		start, was := *pos, *at
		*pos += float64(*vel * dtStep)
		if cell := cellOf(*pos); cell < lo || cell > hi {
			*at = edgeCell(*pos, lo, hi)
			*pos = float64(*at) + vmath.CellCenter
			*vel = -*vel * restitution
			stats.BoundaryReflections++
		} else if *at = cell; checkWall(x-headerOffsetX, y-headerOffsetY) {
			*pos, *at = start, was
			*vel = -*vel * restitution
			stats.WallCollisions++
		}
	}
	for range steps {
		move(&k.PreciseX, &k.VelX, &x, boundMinX, boundMaxX)
		move(&k.PreciseY, &k.VelY, &y, boundMinY, boundMaxY)
	}
	return x, y, stats
}

// bounceSteps is the sub-steps a tick takes for its longest axis travel, each
// within bounceStepLimit until the cap, and the seconds each lasts. The cap comes
// before the conversion, which a travel past an int's range would wrap.
func bounceSteps(travel, dt float64) (steps int, dtStep float64) {
	if !(travel > bounceStepLimit) {
		return 1, dt
	}
	steps = bounceMaxSteps
	if n := travel / bounceStepLimit; n < bounceMaxSteps-1 {
		steps = int(n) + 1
	}
	return steps, dt / float64(steps)
}

// cellOf is int(math.Floor(v)), without the test and the call a floor compiles to
// below GOAMD64=v2, which a bounce would spill its state round. A NaN and what lies
// past an int's range get one of its two ends, outside any bounds short of them.
func cellOf(v float64) int {
	cell := int(v)
	if !(v >= float64(cell)) {
		if v != v {
			return math.MinInt
		}
		cell--
	}
	return cell
}

// WallQueryFunc3D returns true if the body whose corner nearest the origin lies
// on the given cell is blocked
type WallQueryFunc3D func(corner vmath.Point3) bool

// IntegrateWithBounce3D is IntegrateWithBounce in a volume: headerOffset runs from
// the body's corner nearest the origin to its cell, and bounds are the cells the
// position may hold
func IntegrateWithBounce3D(
	k *Kinetic3D,
	dt float64,
	headerOffset vmath.Point3,
	bounds vmath.Box,
	restitution float64,
	checkWall WallQueryFunc3D,
) (vmath.Point3, BounceStats) {
	k.Vel = advance3D(k.Vel, k.Accel, dt)

	steps, dtStep := bounceSteps(max(math.Abs(k.Vel.X*dt), math.Abs(k.Vel.Y*dt), math.Abs(k.Vel.Z*dt)), dt)
	stats := BounceStats{Steps: steps}

	corner := vmath.PointAt3(k.Pos).Sub(headerOffset)
	move := func(pos, vel *float64, at *int, headerOffset, lo, hi int) {
		start, was := *pos, *at
		*pos += float64(*vel * dtStep)
		if cell := cellOf(*pos); cell < lo || cell > hi {
			cell = edgeCell(*pos, lo, hi)
			*pos, *at = float64(cell)+vmath.CellCenter, cell-headerOffset
			*vel = -*vel * restitution
			stats.BoundaryReflections++
		} else if *at = cell - headerOffset; checkWall(corner) {
			*pos, *at = start, was
			*vel = -*vel * restitution
			stats.WallCollisions++
		}
	}
	for range steps {
		move(&k.Pos.X, &k.Vel.X, &corner.X, headerOffset.X, bounds.X, bounds.X+bounds.Width-1)
		move(&k.Pos.Y, &k.Vel.Y, &corner.Y, headerOffset.Y, bounds.Y, bounds.Y+bounds.Height-1)
		move(&k.Pos.Z, &k.Vel.Z, &corner.Z, headerOffset.Z, bounds.Z, bounds.Z+bounds.Depth-1)
	}
	return corner.Add(headerOffset), stats
}
