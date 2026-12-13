package physics_test

import (
	"fmt"

	"github.com/lixenwraith/vmath/physics"
)

// A body homes on a target and settles there.
func ExampleApplyHoming() {
	var k physics.Kinetic
	physics.SetGridPos(&k, 0, 0)
	profile := physics.HomingProfile{BaseSpeed: 6, HomingAccel: 30, Drag: 4, ArrivalRadius: 3, DeadZone: 0.5}
	steps := 0
	for !physics.ApplyHoming(&k, 12.5, 7.5, &profile, 0.05) {
		physics.Integrate(&k, 0.05)
		steps++
	}
	x, y := physics.GridPos(&k)
	fmt.Println(steps, x, y)
	// Output: 56 12 7
}

// A body crosses a room of 10 by 6 cells, bouncing off its bounds and a pillar
// and keeping half its speed at each bounce.
func ExampleIntegrateWithBounce() {
	var k physics.Kinetic
	physics.SetGridPos(&k, 1, 1)
	k.VelX, k.VelY = 9, 4
	pillar := func(x, y int) bool { return x == 6 && y == 3 }
	for range 6 {
		x, y, stats := physics.IntegrateWithBounce(&k, 0.25, 0, 0, 0, 9, 0, 5, 0.5, pillar)
		fmt.Println(x, y, stats.Hit())
	}
	// Output:
	// 3 2 false
	// 5 3 true
	// 4 4 false
	// 3 5 false
	// 2 5 true
	// 1 4 false
}
