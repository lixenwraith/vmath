package vmath

import "math"

// Normalize2D returns a unit vector
func Normalize2D(x, y float64) (float64, float64) {
	magSq := x*x + y*y
	if magSq == 0 {
		return 0, 0
	}
	inv := 1.0 / math.Sqrt(magSq)
	return x * inv, y * inv
}

// Magnitude returns vector length.
// math.Sqrt over math.Hypot: grid magnitudes are nowhere near float64
// overflow, and Hypot's rescaling costs about 1.7 times as much
func Magnitude(x, y float64) float64 {
	return math.Sqrt(MagnitudeSq(x, y))
}

// MagnitudeSq returns squared magnitude without sqrt. Its products round before they
// add, as float64() has them: fused, some targets would put a length at a limit on the
// other side of it.
func MagnitudeSq(x, y float64) float64 {
	return float64(x*x) + float64(y*y)
}

// ClampMagnitude limits vector to maxMag while preserving direction
func ClampMagnitude(x, y, maxMag float64) (float64, float64) {
	magSq := x*x + y*y
	if magSq <= maxMag*maxMag {
		return x, y
	}

	mag := math.Sqrt(magSq)
	if mag == 0 {
		return x, y
	}

	scale := maxMag / mag
	return x * scale, y * scale
}

// RotateVector rotates vector by angle in radians
func RotateVector(x, y, angleRad float64) (float64, float64) {
	i := lutIndex(angleRad)
	cos, sin := CosLUT[i], SinLUT[i]
	return x*cos - y*sin, x*sin + y*cos
}

// ScaleVector multiplies vector by a scalar factor
func ScaleVector(x, y, factor float64) (float64, float64) {
	return x * factor, y * factor
}

// DotProduct returns x1*x2 + y1*y2
func DotProduct(x1, y1, x2, y2 float64) float64 {
	return x1*x2 + y1*y2
}

// Reflect returns velocity reflected off surface with given normal
func Reflect(velX, velY, normalX, normalY float64) (float64, float64) {
	dot := DotProduct(velX, velY, normalX, normalY)
	return velX - 2.0*dot*normalX, velY - 2.0*dot*normalY
}

// Perpendicular returns the vector turned +90°, from +X toward +Y
func Perpendicular(x, y float64) (float64, float64) {
	return -y, x
}
