package vmath_test

import (
	"fmt"

	"github.com/lixenwraith/vmath"
)

// Each consumer draws from a stream of its own, derived from one root seed, so
// one that draws more never shifts another's draws.
func ExampleNewSeededRand() {
	spawn := vmath.NewSeededRand(42, "spawn")
	loot := vmath.NewSeededRand(42, "loot")
	fmt.Println(spawn.Intn(100), spawn.Intn(100), loot.Intn(100))
	// Output: 41 48 53
}

// The cells between two points, both included: a line of sight.
func ExampleNewLine() {
	var cells []vmath.Point
	for l := vmath.NewLine(0, 0, 5, 2); ; l = l.Next() {
		cells = append(cells, vmath.Point{X: l.X(), Y: l.Y()})
		if l.AtEnd() {
			break
		}
	}
	fmt.Println(cells)
	// Output: [{0 0} {1 0} {2 1} {3 1} {4 2} {5 2}]
}

// A precise position lies in the cell its floor names, negative or not, and a
// cell's center is half a cell past its corner.
func ExamplePointAt() {
	fmt.Println(vmath.PointAt(-0.5, 2.25))
	fmt.Println(vmath.Point{X: -1, Y: 2}.Center())
	// Output:
	// {-1 2}
	// -0.5 2.5
}

// A pace easing from rest to two cells a second over one second, then holding
// there: two seconds of it cover three cells.
func ExampleRamp_Cover() {
	pace := vmath.Ramp{}.EaseTo(2*vmath.MicroRate, 1_000_000_000)
	dist, pace := pace.Cover(2_000_000_000)
	fmt.Println(dist/vmath.CellSpan, pace.Rate()/vmath.MicroRate)
	// Output: 3 2
}

// A hash folds strings and words in, bytes too, and its sum is the same on every
// platform and in every process.
func ExampleHash64() {
	fmt.Printf("%#x\n", vmath.NewHash64().Text("row 1").Word(7).Sum64())
	// Output: 0xcd846f93421c6209
}
