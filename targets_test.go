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

// drifts are the functions whose floats end in other bits from one target to another:
// they add products, which some targets fuse into one rounding, or stand on math's.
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
// largest at hand in their call, sum over a thousand calls to what they do on amd64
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
		for _, name := range slices.Sorted(maps.Keys(drifts)) {
			if want, ok := held[name]; !ok || !(math.Abs(sums[name]-want) <= within) {
				t.Errorf("%s sums to %v, on amd64 %v", name, sums[name], want)
			}
		}
		t.Errorf("%s is amd64's: where a result was meant to move, run go generate there", file)
	}
}
