package vmath

import "math"

// GridTraverser implements a zero-allocation iterator for Supercover DDA grid
// traversal. Declare it before the loop it runs, whose clause would copy it each turn.
// A segment with an end that is a NaN, an infinity or past an int's range is its
// start's cell alone.
type GridTraverser struct {
	currX, currY     int
	targetX, targetY int
	stepX, stepY     int

	tMaxX, tMaxY     float64
	tDeltaX, tDeltaY float64

	started bool
}

// NewGridTraverser creates a new iterator from (x1, y1) to (x2, y2) in float64 space
func NewGridTraverser(x1, y1, x2, y2 float64) GridTraverser {
	if !hasCell(x1) || !hasCell(y1) || !hasCell(x2) || !hasCell(y2) {
		x2, y2 = x1, y1
	}
	fx, fy := math.Floor(x1), math.Floor(y1)
	target := PointAt(x2, y2)
	stepX, tMaxX, tDeltaX := traverseAxis(x1, fx, x2-x1)
	stepY, tMaxY, tDeltaY := traverseAxis(y1, fy, y2-y1)
	return GridTraverser{
		currX: int(fx), currY: int(fy), targetX: target.X, targetY: target.Y,
		stepX: stepX, stepY: stepY, tMaxX: tMaxX, tMaxY: tMaxY, tDeltaX: tDeltaX, tDeltaY: tDeltaY,
	}
}

// hasCell reports whether an int can name the cell a coordinate lies in. A NaN, an
// infinity and what lies past an int's range convert to some other cell, which a walk
// may never come to.
func hasCell(v float64) bool { return v >= math.MinInt && v < -math.MinInt }

// traverseAxis is one axis of a traversal from a, whose floor is given, over d: its
// unit step, and the segment's parameter at its first cell boundary and from one
// boundary to the next
func traverseAxis(a, floor, d float64) (step int, tMax, tDelta float64) {
	if d == 0 {
		return 1, math.MaxFloat64, 0
	}
	tDelta = math.Abs(1.0 / d)
	// Both gaps are taken and one kept as bits, by a conditional move: a segment's
	// way is a coin toss to a branch
	step, gap, back := 1, math.Float64bits(floor+1.0-a), math.Float64bits(a-floor)
	if d < 0 {
		step, gap = -1, back
	}
	return step, math.Float64frombits(gap) * tDelta, tDelta
}

// Next advances to the next cell the segment passes, the first call keeping the
// start, and is false once the target's cell has been visited
func (t *GridTraverser) Next() bool {
	if !t.started {
		t.started = true
		return true
	}
	if t.currX == t.targetX && t.currY == t.targetY {
		return false
	}

	if t.tMaxX < t.tMaxY {
		if t.currX != t.targetX {
			t.currX += t.stepX
			t.tMaxX += t.tDeltaX
		} else {
			t.currY += t.stepY
			t.tMaxY += t.tDeltaY
		}
	} else if t.tMaxX > t.tMaxY {
		if t.currY != t.targetY {
			t.currY += t.stepY
			t.tMaxY += t.tDeltaY
		} else {
			t.currX += t.stepX
			t.tMaxX += t.tDeltaX
		}
	} else {
		if t.currX != t.targetX {
			t.currX += t.stepX
			t.tMaxX += t.tDeltaX
		}
		if t.currY != t.targetY {
			t.currY += t.stepY
			t.tMaxY += t.tDeltaY
		}
	}

	return true
}

// Pos is the current cell
func (t *GridTraverser) Pos() (int, int) {
	return t.currX, t.currY
}

// GridTraverser3 is GridTraverser through a volume: an axis short of the target
// steps unless another short of it crosses its boundary sooner, so a segment in
// one plane visits the cells GridTraverser does
type GridTraverser3 struct {
	curr, target, step Point3
	tMax, tDelta       Vec3
	started            bool
}

// NewGridTraverser3 creates a new iterator from a to b in float64 space
func NewGridTraverser3(a, b Vec3) GridTraverser3 {
	if !hasCell(a.X) || !hasCell(a.Y) || !hasCell(a.Z) || !hasCell(b.X) || !hasCell(b.Y) || !hasCell(b.Z) {
		b = a
	}
	fx, fy, fz := math.Floor(a.X), math.Floor(a.Y), math.Floor(a.Z)
	target := PointAt3(b)
	stepX, tMaxX, tDeltaX := traverseAxis(a.X, fx, b.X-a.X)
	stepY, tMaxY, tDeltaY := traverseAxis(a.Y, fy, b.Y-a.Y)
	stepZ, tMaxZ, tDeltaZ := traverseAxis(a.Z, fz, b.Z-a.Z)
	return GridTraverser3{
		curr: Point3{X: int(fx), Y: int(fy), Z: int(fz)}, target: target,
		tMax: Vec3{X: tMaxX, Y: tMaxY, Z: tMaxZ}, tDelta: Vec3{X: tDeltaX, Y: tDeltaY, Z: tDeltaZ},
		step: Point3{X: stepX, Y: stepY, Z: stepZ},
	}
}

// Next moves to the next cell the segment passes, as GridTraverser.Next does
func (t *GridTraverser3) Next() bool {
	if !t.started {
		t.started = true
		return true
	}
	if t.curr == t.target {
		return false
	}
	// least is the soonest crossing among the axes short of the target
	x, y, z := t.curr.X != t.target.X, t.curr.Y != t.target.Y, t.curr.Z != t.target.Z
	least := math.Inf(1)
	if x {
		least = t.tMax.X
	}
	if y && t.tMax.Y < least {
		least = t.tMax.Y
	}
	if z && t.tMax.Z < least {
		least = t.tMax.Z
	}
	if x && !(least < t.tMax.X) {
		t.curr.X += t.step.X
		t.tMax.X += t.tDelta.X
	}
	if y && !(least < t.tMax.Y) {
		t.curr.Y += t.step.Y
		t.tMax.Y += t.tDelta.Y
	}
	if z && !(least < t.tMax.Z) {
		t.curr.Z += t.step.Z
		t.tMax.Z += t.tDelta.Z
	}
	return true
}

// Pos is the current cell
func (t *GridTraverser3) Pos() Point3 { return t.curr }

// Centroid returns the mean of the cells' centers, or (0,0) for none;
// PointAt of it is the cell nearest the centroid
func Centroid(cells []Point) (float64, float64) {
	if len(cells) == 0 {
		return 0, 0
	}
	var sumX, sumY int
	for _, c := range cells {
		sumX, sumY = sumX+c.X, sumY+c.Y
	}
	count := float64(len(cells))
	return float64(sumX)/count + CellCenter, float64(sumY)/count + CellCenter
}

// Ray is a straight strip of cells from (X, Y) toward (DX, DY), in any direction:
// steps 1 to Length along its major axis, each spanning Half(step) cells either
// side of the line across the minor axis — Near up to step Knee, Far beyond it. A
// ray aimed at a cell whose major distance is Knee passes through that cell.
type Ray struct {
	X, Y         int
	DX, DY       float64
	Length, Knee int
	Near, Far    int
}

func (r *Ray) xMajor() bool { return math.Abs(r.DX) >= math.Abs(r.DY) }

// minorAt is a line's offset across its major axis at step i, its direction
// running minor for every major
func minorAt(i int, minor, major float64) int {
	return roundInt(float64(i) * minor / math.Abs(major))
}

// roundInt is int(math.Round(x)): a half goes away from zero, which adding the
// float64 under a half and truncating does, where a half itself would carry the
// float64 under it to 1
func roundInt(x float64) int {
	const half = 0.49999999999999994
	if x < 0 {
		return int(x - half)
	}
	return int(x + half)
}

// signInt is int(Sign(x))
func signInt(x float64) int {
	s := 0
	if x > 0 {
		s = 1
	}
	if x < 0 {
		s = -1
	}
	return s
}

// Center returns the line's cell at step i
func (r Ray) Center(i int) (int, int) { return rayCell(r.X, r.Y, i, 0, r.DX, r.DY) }

// rayCell is Cell on the fields it reads, passed in registers where the receiver
// would be copied to the stack
func rayCell(x, y, i, across int, dx, dy float64) (int, int) {
	if math.Abs(dx) >= math.Abs(dy) {
		if dx != 0 {
			x += i * signInt(dx)
			y += minorAt(i, dy, dx)
		}
		return x, y + across
	}
	return x + minorAt(i, dx, dy) + across, y + i*signInt(dy)
}

// Widen sets the cells the ray spans either side of its line so that it stands
// near and far columns across on screen whichever way it runs, a row being as tall
// as 1/aspect columns are wide
func (r *Ray) Widen(near, far float64, aspect Aspect) {
	run := math.Hypot(r.DX, aspect.Circular(r.DY))
	// Cells across the minor axis for each column across the ray
	per := 0.0
	switch {
	case run == 0:
	case r.xMajor():
		per = float64(aspect) * run / math.Abs(r.DX)
	default:
		per = run / math.Abs(aspect.Circular(r.DY))
	}
	r.Near, r.Far = sideCells((float64(near*per)-1)/2), sideCells((float64(far*per)-1)/2)
}

// sideCells is side cells rounded, none for a count below one or that no int holds
func sideCells(side float64) int {
	if !hasCell(side) {
		return 0
	}
	return max(roundInt(side), 0)
}

// Pace is the columns on screen a step along the ray covers
func (r Ray) Pace(aspect Aspect) float64 {
	major := max(math.Abs(r.DX), math.Abs(r.DY))
	if major == 0 {
		return 0
	}
	return math.Hypot(r.DX, aspect.Circular(r.DY)) / major
}

// Half is the cells either side of the line at step i
func (r Ray) Half(i int) int {
	if i <= r.Knee {
		return r.Near
	}
	return r.Far
}

// Across is the step from one cell of the ray to the next across its line
func (r Ray) Across() (dx, dy int) {
	if r.xMajor() {
		return 0, 1
	}
	return 1, 0
}

// Cell returns the cell `across` cells to the side of the line at step i
func (r Ray) Cell(i, across int) (int, int) { return rayCell(r.X, r.Y, i, across, r.DX, r.DY) }

// Contains reports whether a cell lies inside the ray
func (r Ray) Contains(x, y int) bool {
	i, off, major, minor := x-r.X, y-r.Y, r.DX, r.DY
	if !r.xMajor() {
		i, off, major, minor = off, i, minor, major
	}
	if major < 0 {
		i = -i
	}
	if i < 1 || i > r.Length || !(math.Abs(major) > 0) {
		return false
	}
	return IntAbs(off-minorAt(i, minor, major)) <= r.Half(i)
}

// Run is how many steps the ray runs before the first cell blocked reports, limit
// at most; a ray with no direction runs none
func (r Ray) Run(limit int, blocked func(x, y int) bool) int {
	if r.DX == 0 && r.DY == 0 {
		return 0
	}
	for i := 1; i <= limit; i++ {
		if x, y := r.Center(i); blocked(x, y) {
			return i - 1
		}
	}
	return limit
}

// Octants are the eight grid directions clockwise from east, y growing down
var Octants = [8][2]int{{1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}}

// ShadowCast lights a wedge out from (x, y) along (dx, dy), one of the four axis
// directions, up to reach cells: spread cells across for each along, either side, or
// nothing for a spread no int holds. A cell opaque reports is lit and shades what lies
// behind it, an open one is lit where its middle is in sight: symmetric shadowcasting,
// so of two open cells, each casting toward the other, both see the other or neither.
func ShadowCast(x, y, dx, dy int, spread float64, reach int, opaque func(x, y int) bool, lit func(x, y int)) {
	// out marks a side where the cast over a whole quadrant runs on past the wedge:
	// where that edge meets a cell boundary, the cell beyond is scanned but not lit,
	// so a gap opening on the edge itself opens as it would unclipped.
	type row struct {
		depth            int
		start, end       float64
		outStart, outEnd bool
	}
	if !hasCell(spread) {
		return // a row without end, or for a NaN of no cells
	}
	px, py := IntAbs(dy), IntAbs(dx)
	slope := func(depth, col int) float64 { return float64(2*col-1) / float64(2*depth) }
	var buf [16]row // the rows pending at once, 14 at most in casts over random walls
	rows := append(buf[:0], row{1, -spread, spread, true, true})
	for len(rows) > 0 {
		r := rows[len(rows)-1]
		rows = rows[:len(rows)-1]
		if r.depth > reach || r.start > r.end {
			continue
		}
		d := float64(r.depth)
		start, end := float64(d*r.start), float64(d*r.end) // rounded, so every target meets the same boundaries
		lo, hi := int(math.Floor(start+0.5)), int(math.Ceil(end-0.5))
		first, last := lo, hi
		if r.outStart && start+0.5 == float64(lo) {
			first--
		}
		if r.outEnd && end-0.5 == float64(hi) {
			last++
		}
		cx, cy := x+r.depth*dx+first*px, y+r.depth*dy+first*py
		wasWall := true
		for col := first; col <= last; col, cx, cy = col+1, cx+px, cy+py {
			wall := opaque(cx, cy)
			if col >= lo && col <= hi && (wall || float64(col) >= start && float64(col) <= end) {
				lit(cx, cy)
			}
			if col > first && wall != wasWall {
				if wall {
					rows = append(rows, row{r.depth + 1, r.start, slope(r.depth, col), r.outStart, false})
				} else {
					r.start, r.outStart = slope(r.depth, col), false
				}
			}
			wasWall = wall
		}
		if !wasWall {
			rows = append(rows, row{r.depth + 1, r.start, r.end, r.outStart, r.outEnd})
		}
	}
}
