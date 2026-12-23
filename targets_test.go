package vmath_test

import (
	"encoding/json"
	"flag"
	"maps"
	"math"
	"os"
	"reflect"
	"runtime"
	"slices"
	"testing"

	"github.com/lixenwraith/vmath"
	"github.com/lixenwraith/vmath/physics"
)

//go:generate go test -run ^TestEveryTargetAnswersAsAMD64$ -update

// drifts are the functions whose floats may end in other bits on another target: they
// add products, which some targets fuse into one rounding, or stand on math's.
// The runtime cannot name them, as it may give the name of what one inlines.
var drifts = map[string]any{
	"AngleToEllipsePos":                   vmath.AngleToEllipsePos,
	"AppendDistributedAngles":             vmath.AppendDistributedAngles,
	"AppendUnblockedArcs":                 vmath.AppendUnblockedArcs,
	"Basis3.Local":                        vmath.Basis3.Local,
	"Basis3.TurnX":                        vmath.Basis3.TurnX,
	"Basis3.TurnY":                        vmath.Basis3.TurnY,
	"Basis3.TurnZ":                        vmath.Basis3.TurnZ,
	"Basis3.World":                        vmath.Basis3.World,
	"BasisAlong":                          vmath.BasisAlong,
	"ClampMagnitude":                      vmath.ClampMagnitude,
	"CosLerp":                             vmath.CosLerp,
	"DecayDt":                             vmath.DecayDt,
	"DistributeAngles":                    vmath.DistributeAngles,
	"DotProduct":                          vmath.DotProduct,
	"EllipseAlpha":                        vmath.EllipseAlpha,
	"EllipseDistSq":                       vmath.EllipseDistSq,
	"EllipsoidDistSq":                     vmath.EllipsoidDistSq,
	"ExpDecay":                            vmath.ExpDecay,
	"FindUnblockedArcs":                   vmath.FindUnblockedArcs,
	"FocalLength":                         vmath.FocalLength,
	"Lerp":                                vmath.Lerp,
	"Magnitude":                           vmath.Magnitude,
	"MagnitudeSq":                         vmath.MagnitudeSq,
	"Normalize2D":                         vmath.Normalize2D,
	"Ray.Pace":                            vmath.Ray.Pace,
	"Reflect":                             vmath.Reflect,
	"RotateVector":                        vmath.RotateVector,
	"SinLerp":                             vmath.SinLerp,
	"Smoothstep":                          vmath.Smoothstep,
	"Vec3.ClampMagnitude":                 vmath.Vec3.ClampMagnitude,
	"Vec3.Cross":                          vmath.Vec3.Cross,
	"Vec3.DampDt":                         vmath.Vec3.DampDt,
	"Vec3.Dot":                            vmath.Vec3.Dot,
	"Vec3.Lerp":                           vmath.Vec3.Lerp,
	"Vec3.Magnitude":                      vmath.Vec3.Magnitude,
	"Vec3.MagnitudeSq":                    vmath.Vec3.MagnitudeSq,
	"Vec3.Normalize":                      vmath.Vec3.Normalize,
	"Vec3.Reflect":                        vmath.Vec3.Reflect,
	"Vec3.Rotate":                         vmath.Vec3.Rotate,
	"Vec3.RotateSinCos":                   vmath.Vec3.RotateSinCos,
	"physics.ApplyCollision":              physics.ApplyCollision,
	"physics.ApplyCollision3D":            physics.ApplyCollision3D,
	"physics.ApplyHoming":                 physics.ApplyHoming,
	"physics.ApplyHoming for ten seconds": homedTenSeconds,
	"physics.ApplyHoming3D":               physics.ApplyHoming3D,
	"physics.ApplyHomingScaled":           physics.ApplyHomingScaled,
	"physics.ApplyHomingScaled3D":         physics.ApplyHomingScaled3D,
	"physics.ApplyLinearDrag":             physics.ApplyLinearDrag,
	"physics.ApplyLinearDrag3D":           physics.ApplyLinearDrag3D,
	"physics.ApplyOffsetCollision":        physics.ApplyOffsetCollision,
	"physics.ApplyOffsetCollision3D":      physics.ApplyOffsetCollision3D,
	"physics.ApplyQuadraticDrag":          physics.ApplyQuadraticDrag,
	"physics.ApplyQuadraticDrag3D":        physics.ApplyQuadraticDrag3D,
	"physics.CollisionImpulse":            physics.CollisionImpulse,
	"physics.CollisionImpulse3D":          physics.CollisionImpulse3D,
	"physics.ElasticCollision3D":          physics.ElasticCollision3D,
	"physics.GravitationalAccel3D":        physics.GravitationalAccel3D,
	"physics.GravitationalAccelWithRepulsion3D": physics.GravitationalAccelWithRepulsion3D,
	"physics.ImpulseFromProfile":                physics.ImpulseFromProfile,
	"physics.ImpulseFromProfile3D":              physics.ImpulseFromProfile3D,
	"physics.Integrate":                         physics.Integrate,
	"physics.Integrate3D":                       physics.Integrate3D,
	"physics.IntegratePosition":                 physics.IntegratePosition,
	"physics.IntegratePosition3D":               physics.IntegratePosition3D,
	"physics.OffsetCollisionImpulse":            physics.OffsetCollisionImpulse,
	"physics.OffsetCollisionImpulse3D":          physics.OffsetCollisionImpulse3D,
	"physics.OrbitalAttraction":                 physics.OrbitalAttraction,
	"physics.OrbitalAttraction3D":               physics.OrbitalAttraction3D,
	"physics.OrbitalDamp":                       physics.OrbitalDamp,
	"physics.OrbitalDamp3D":                     physics.OrbitalDamp3D,
	"physics.OrbitalEquilibrium":                physics.OrbitalEquilibrium,
	"physics.OrbitalEquilibrium3D":              physics.OrbitalEquilibrium3D,
	"physics.OrbitalInsert":                     physics.OrbitalInsert,
	"physics.OrbitalInsert3D":                   physics.OrbitalInsert3D,
	"physics.SeparateOverlap3D":                 physics.SeparateOverlap3D,
	"physics.SpringToRest":                      physics.SpringToRest,
	"physics.SpringToRest3D":                    physics.SpringToRest3D,
	"physics.TurnSeverity":                      physics.TurnSeverity,
	"physics.TurnSeverity3D":                    physics.TurnSeverity3D,
}

// ties are questions whose round values lie exactly at a limit or on a cell's edge, by
// the function they ask: every target decides them as amd64 does
var ties = map[string]func(answer func(...int)){
	"CircleContains":  touching(func(d vmath.Vec3, r float64) bool { return d.Z == 0 && vmath.CircleContains(d.X, d.Y, r*r) }),
	"EllipseContains": touching(func(d vmath.Vec3, r float64) bool { return vmath.EllipseContains(d.X, d.Y, 1/(r*r), 1/(r*r)) }),
	"EllipsoidContains": touching(func(d vmath.Vec3, r float64) bool {
		return vmath.EllipsoidContains(d, vmath.EllipsoidInvRadiiSq(r, r, r))
	}),
	"Vec3.Magnitude": touching(func(d vmath.Vec3, r float64) bool { return d.Magnitude() <= r }),
	"physics.ApplyHoming": touching(func(d vmath.Vec3, r float64) bool {
		return d.Z == 0 && physics.ApplyHoming(&physics.Kinetic{}, d.X, d.Y, &physics.HomingProfile{DeadZone: r}, 0.016)
	}),
	"physics.ApplyHoming3D": touching(func(d vmath.Vec3, r float64) bool {
		return physics.ApplyHoming3D(&physics.Kinetic3D{}, d, &physics.HomingProfile{DeadZone: r}, 0.016)
	}),
	"physics.ElasticCollision3D": touching(func(d vmath.Vec3, _ float64) bool {
		square := vmath.Vec3{X: d.Y, Y: -d.X}
		return physics.ElasticCollision3D(&vmath.Vec3{}, &d, &square, &vmath.Vec3{}, 1, 1, 1)
	}),
	"physics.SeparateOverlap3D": touching(func(d vmath.Vec3, r float64) bool {
		return physics.SeparateOverlap3D(&vmath.Vec3{}, &d, r/2, r/2, 1, 1)
	}),
	"physics.Integrate": flying(func(k *physics.Kinetic3D, dt float64) vmath.Point3 {
		return flat(k, func(k *physics.Kinetic) (int, int) { return physics.Integrate(k, dt) })
	}),
	"physics.Integrate3D": flying(physics.Integrate3D),
	"physics.IntegratePosition": flying(func(k *physics.Kinetic3D, dt float64) vmath.Point3 {
		return flat(k, func(k *physics.Kinetic) (int, int) { return physics.IntegratePosition(k, dt) })
	}),
	"physics.IntegratePosition3D": flying(physics.IntegratePosition3D),
	"physics.IntegrateWithBounce": flying(func(k *physics.Kinetic3D, dt float64) vmath.Point3 {
		return flat(k, func(k *physics.Kinetic) (int, int) {
			x, y, _ := physics.IntegrateWithBounce(k, dt, 0, 0, 0, 59, 0, 29, 1, func(x, y int) bool { return x == 40 && y > 5 })
			return x, y
		})
	}),
	"physics.IntegrateWithBounce3D": flying(func(k *physics.Kinetic3D, dt float64) vmath.Point3 {
		cell, _ := physics.IntegrateWithBounce3D(k, dt, vmath.Point3{}, vmath.Box{Width: 60, Height: 30, Depth: 9}, 1,
			func(c vmath.Point3) bool { return c.X == 40 && c.Y > 5 })
		return cell
	}),
	"AngleToGridPos": func(answer func(...int)) {
		for r := 0.5; r <= 30; r += 0.5 {
			for turn := range 72 {
				answer(vmath.AngleToGridPos(vmath.DegToRad(float64(5*turn)), 40, 20, r, r*0.4))
			}
		}
	},
	"AppendEllipseGrid": func(answer func(...int)) {
		for r := 0.5; r <= 30; r += 0.5 {
			for _, count := range []int{12, 16, 36, 64} {
				for _, c := range vmath.SampleEllipseGrid(40, 20, r, r*0.4, count) {
					answer(c[:]...)
				}
			}
		}
	},
	"Ray.Widen": func(answer func(...int)) {
		for x := range 25 {
			for y := range 25 {
				for tenths := 1; tenths <= 20; tenths++ {
					for width := 1.0; width <= 9; width++ {
						ray := vmath.Ray{DX: float64(x), DY: float64(y)}
						ray.Widen(width, width*1.5, vmath.Aspect(float64(tenths)/10))
						answer(ray.Near, ray.Far)
					}
				}
			}
		}
	},
	"ShadowCast": func(answer func(...int)) {
		for twentieths := range 41 {
			for walls := range uint64(60) {
				vmath.ShadowCast(0, 0, 1, 0, float64(twentieths)/20, 24,
					func(x, y int) bool { return vmath.Mix64(walls<<32^uint64(1000*x+y))%7 == 0 }, func(x, y int) { answer(x, y) })
			}
		}
	},
}

// touching asks about each offset in tenths, and the exact length it reaches
func touching(ask func(d vmath.Vec3, reach float64) bool) func(func(...int)) {
	return func(answer func(...int)) {
		for i := range 41 {
			for j := range 41 {
				for k := range 13 {
					d := vmath.Vec3{X: float64(i) / 10, Y: float64(j) / 10, Z: float64(k) / 10}
					yes := 0
					if ask(d, math.Sqrt(float64(i*i+j*j+k*k))/10) {
						yes = 1
					}
					answer(yes)
				}
			}
		}
	}
}

// flying steps a body 200 ticks from a cell's middle at each half cell a second to 40
func flying(step func(k *physics.Kinetic3D, dt float64) vmath.Point3) func(func(...int)) {
	return func(answer func(...int)) {
		for _, dt := range []float64{0.016, 0.02, 0.025, 0.05} {
			for v := -40.0; v <= 40; v += 0.5 {
				k := physics.Kinetic3D{
					Pos:   vmath.Vec3{X: 10.5, Y: 5.5, Z: 3.5},
					Vel:   vmath.Vec3{X: v, Y: v / 2, Z: v / 4},
					Accel: vmath.Vec3{X: -2.5, Y: -1.25},
				}
				for range 200 {
					c := step(&k, dt)
					answer(c.X, c.Y, c.Z)
				}
			}
		}
	}
}

// flat steps the body a volume's makes on its floor
func flat(k *physics.Kinetic3D, step func(*physics.Kinetic) (int, int)) vmath.Point3 {
	f := physics.Kinetic{PreciseX: k.Pos.X, PreciseY: k.Pos.Y, VelX: k.Vel.X, VelY: k.Vel.Y, AccelX: k.Accel.X, AccelY: k.Accel.Y}
	x, y := step(&f)
	k.Pos.X, k.Pos.Y, k.Vel.X, k.Vel.Y = f.PreciseX, f.PreciseY, f.VelX, f.VelY
	return vmath.Point3{X: x, Y: y}
}

func homedTenSeconds(k physics.Kinetic, toX, toY float64) physics.Kinetic {
	p := physics.HomingProfile{BaseSpeed: 30, HomingAccel: 60, Drag: 2, ArrivalRadius: 6, ArrivalDragBoost: 2}
	k.AccelX, k.AccelY = 0, 0
	for range 600 {
		physics.ApplyHoming(&k, toX, toY, &p, 1.0/60)
		physics.Integrate(&k, 1.0/60)
	}
	return k
}

// drawer fills arguments with round values and with vectors along those before them:
// where sums cancel is where a rounding more or less can show whole
type drawer struct {
	rng   *vmath.FastRand
	drawn []float64
	left  int // floats still to come of the vector at hand
	along float64
}

var (
	rounds = []float64{0, 1, -1, 0.5, 2, 3, -3, 10, 0.1, 1.0 / 3, 40.5, -7.25, 0.016, 0.7, 25, -12}
	ratios = []float64{0, 0, 0, 0, 1, -1, 2, -0.5, 0.1, 1.0 / 3, -3.7}
)

// float is the next part of a vector of n
func (d *drawer) float(n int) float64 {
	if d.left == 0 {
		d.left, d.along = n, ratios[d.rng.Intn(len(ratios))]
	}
	d.left--
	v := rounds[d.rng.Intn(len(rounds))]
	if d.rng.Intn(2) == 0 {
		v = d.rng.Float64()*8 - 4
	}
	if i := len(d.drawn) - n; i >= 0 && d.along != 0 {
		v = d.drawn[i] * d.along
	}
	d.drawn = append(d.drawn, v)
	return v
}

func (d *drawer) fill(v reflect.Value, n int) {
	switch v.Kind() {
	case reflect.Float64:
		v.SetFloat(d.float(n))
	case reflect.Int:
		v.SetInt(int64(d.rng.Intn(12)))
	case reflect.Bool:
		v.SetBool(d.rng.Intn(2) == 0)
	case reflect.Slice:
		v.Set(reflect.MakeSlice(v.Type(), 8, 8))
		for i := range v.Len() {
			d.fill(v.Index(i), n)
		}
	case reflect.Struct:
		if v.Type() == reflect.TypeFor[vmath.Vec3]() {
			d.left, n = 0, 3
		}
		for i := range v.NumField() {
			d.fill(v.Field(i), n)
		}
	case reflect.Pointer:
		if v.Type() == reflect.TypeFor[*vmath.FastRand]() {
			v.Set(reflect.ValueOf(vmath.NewFastRand(d.rng.Next())))
			return
		}
		v.Set(reflect.New(v.Type().Elem()))
		d.fill(v.Elem(), n)
	}
}

// floats are what v holds of them, through pointers
func floats(to []float64, v reflect.Value) []float64 {
	switch v.Kind() {
	case reflect.Float64:
		to = append(to, v.Float())
	case reflect.Slice:
		for i := range v.Len() {
			to = floats(to, v.Index(i))
		}
	case reflect.Struct:
		for i := range v.NumField() {
			to = floats(to, v.Field(i))
		}
	case reflect.Pointer:
		if !v.IsNil() {
			to = floats(to, v.Elem())
		}
	}
	return to
}

// TestEveryTargetAnswersAsAMD64: the floats each function returns or writes, over the
// largest at hand in their call, sum over a thousand calls to what they do on amd64,
// and a tie falls to the side it falls to there
func TestEveryTargetAnswersAsAMD64(t *testing.T) {
	const calls, within = 1000, 1e-11
	const file = "testdata/amd64.json"
	sums := map[string]float64{}
	for _, name := range slices.Sorted(maps.Keys(drifts)) {
		fn := reflect.ValueOf(drifts[name])
		d := drawer{rng: vmath.NewFastRand(vmath.DeriveSeed(1, name))}
		for range calls {
			d.drawn, d.left = d.drawn[:0], 0
			args := make([]reflect.Value, fn.Type().NumIn())
			for i := range args {
				args[i] = reflect.New(fn.Type().In(i)).Elem()
				d.fill(args[i], 2)
			}
			var given, got []float64
			for _, a := range args {
				given = floats(given, a)
			}
			for _, r := range append(fn.Call(args), args...) {
				got = floats(got, r)
			}
			largest := 0.0
			for _, v := range append(given, got...) {
				if v = math.Abs(v); v <= math.MaxFloat64 {
					largest = max(largest, v)
				}
			}
			for _, v := range got {
				if v = v / largest; !(math.Abs(v) <= 1) {
					v = 1 // no number, or nothing but zeros
				}
				sums[name] += v
			}
		}
	}
	for name, ask := range ties {
		h := vmath.NewHash64()
		ask(func(cells ...int) {
			for _, c := range cells {
				h = h.Word(uint64(int64(c)))
			}
		})
		sums["ties at "+name] = float64(h.Sum64() >> 11) // as much of it as a float64 holds
	}
	if flag.Lookup("update").Value.String() == "true" {
		if runtime.GOARCH != "amd64" {
			t.Fatal("-update runs on amd64")
		}
		data, err := json.MarshalIndent(sums, "", "\t")
		if err != nil {
			t.Fatal(err)
		}
		if err := os.WriteFile(file, append(data, '\n'), 0o644); err != nil {
			t.Fatal(err)
		}
	}
	data, err := os.ReadFile(file)
	if err != nil {
		t.Fatal(err)
	}
	var held map[string]float64
	if err := json.Unmarshal(data, &held); err != nil {
		t.Fatal(err)
	}
	if !maps.EqualFunc(held, sums, func(a, b float64) bool { return math.Abs(a-b) <= within }) {
		for _, name := range slices.Sorted(maps.Keys(sums)) {
			if want, ok := held[name]; !ok || !(math.Abs(sums[name]-want) <= within) {
				t.Errorf("%s sums to %v, on amd64 %v", name, sums[name], want)
			}
		}
		t.Errorf("%s is amd64's: where a result was meant to move, run go generate there", file)
	}
}
