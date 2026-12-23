//go:build !goexperiment.simd || !amd64 || amd64.v3

package vmath

// ellipseCells sets no cell in a build without vectors, so the plain loop sets all.
// At GOAMD64=v3 that loop fuses its multiply-adds, which the vectors would not.
func ellipseCells([][2]int, float64, float64, float64, float64, int) int { return 0 }

func flagBits(flags []bool) uint64 { return packFlags(flags) }
