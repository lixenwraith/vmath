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
// checkWall is asked about to the position's cell; the bounds are the first and
// last cells, both inclusive, the position may hold; restitution is the speed a
// bounce off either keeps (1 elastic, 0 sticky). Returns the cell and the contacts.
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
	k.VelX += k.AccelX * dt
	k.VelY += k.AccelY * dt

	steps := bounceSteps(math.Max(math.Abs(k.VelX*dt), math.Abs(k.VelY*dt)))
	dtStep := dt / float64(steps)
	stats := BounceStats{Steps: steps}

	// An axis moves, then reflects off its bounds or steps back from a wall; the
	// cell is kept across the moves, so each floors one coordinate
	x, y := GridPos(k)
	for range steps {
		start := k.PreciseX
		k.PreciseX += k.VelX * dtStep
		if cell, reflected := reflectCell(&k.PreciseX, &k.VelX, boundMinX, boundMaxX); reflected {
			stats.BoundaryReflections++
			k.VelX *= restitution
			x = cell
		} else if checkWall(cell-headerOffsetX, y-headerOffsetY) {
			stats.WallCollisions++
			k.PreciseX = start
			k.VelX = -k.VelX * restitution
		} else {
			x = cell
		}

		start = k.PreciseY
		k.PreciseY += k.VelY * dtStep
		if cell, reflected := reflectCell(&k.PreciseY, &k.VelY, boundMinY, boundMaxY); reflected {
			stats.BoundaryReflections++
			k.VelY *= restitution
			y = cell
		} else if checkWall(x-headerOffsetX, cell-headerOffsetY) {
			stats.WallCollisions++
			k.PreciseY = start
			k.VelY = -k.VelY * restitution
		} else {
			y = cell
		}
	}
	return x, y, stats
}

// bounceSteps is the sub-steps a tick takes for its longest axis travel, each
// within bounceStepLimit until the cap
func bounceSteps(maxDist float64) int {
	steps := 1
	if maxDist > bounceStepLimit {
		steps = int(maxDist/bounceStepLimit) + 1
	}
	return min(steps, bounceMaxSteps)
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
	k.Vel = k.Vel.Add(k.Accel.Scale(dt))

	steps := bounceSteps(max(math.Abs(k.Vel.X*dt), math.Abs(k.Vel.Y*dt), math.Abs(k.Vel.Z*dt)))
	dtStep := dt / float64(steps)
	stats := BounceStats{Steps: steps}

	corner := vmath.PointAt3(k.Pos).Sub(headerOffset)
	move := func(pos, vel *float64, at *int, headerOffset, lo, hi int) {
		start, was := *pos, *at
		*pos += *vel * dtStep
		cell, reflected := reflectCell(pos, vel, lo, hi)
		*at = cell - headerOffset
		if reflected {
			stats.BoundaryReflections++
			*vel *= restitution
		} else if checkWall(corner) {
			stats.WallCollisions++
			*pos, *at = start, was
			*vel = -*vel * restitution
		}
	}
	for range steps {
		move(&k.Pos.X, &k.Vel.X, &corner.X, headerOffset.X, bounds.X, bounds.X+bounds.Width-1)
		move(&k.Pos.Y, &k.Vel.Y, &corner.Y, headerOffset.Y, bounds.Y, bounds.Y+bounds.Height-1)
		move(&k.Pos.Z, &k.Vel.Z, &corner.Z, headerOffset.Z, bounds.Z, bounds.Z+bounds.Depth-1)
	}
	return corner.Add(headerOffset), stats
}
