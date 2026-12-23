//go:build goexperiment.simd && !amd64.v3

package vmath

import (
	"math"
	"simd/archsimd"
	"unsafe"
)

// ellipseCells sets the leading cells from the table's angles, a stride of bins
// apart, and returns how many: none where a coordinate may leave an int32. Its loop
// holds no scalar float and no zeroed array, as each is an SSE move, which costs
// hundreds of cycles beside a live AVX register.
func ellipseCells(cells [][2]int, cx, cy, rx, ry float64, stride int) int {
	if len(cells) < 4 || !archsimd.X86.AVX2() || !(math.Abs(cx)+math.Abs(rx) < math.MaxInt32) || !(math.Abs(cy)+math.Abs(ry) < math.MaxInt32) {
		return 0
	}
	cos, sin := (*[LUTSize]uint64)(unsafe.Pointer(&CosLUT)), (*[LUTSize]uint64)(unsafe.Pointer(&SinLUT))
	vcx, vcy := archsimd.BroadcastFloat64x4(cx), archsimd.BroadcastFloat64x4(cy)
	vrx, vry := archsimd.BroadcastFloat64x4(rx), archsimd.BroadcastFloat64x4(ry)
	n := len(cells) &^ 3
	for i := 0; i < n; i += 4 {
		x := vcx.Add(fourBins(cos, i*stride, stride).Mul(vrx)).Floor().ConvertToInt32()
		y := vcy.Add(fourBins(sin, i*stride, stride).Mul(vry)).Floor().ConvertToInt32()
		four := (*[4][2]int)(cells[i:])
		x.InterleaveLo(y).ExtendToInt64().StoreArray((*[4]int64)(unsafe.Pointer(&four[0])))
		x.InterleaveHi(y).ExtendToInt64().StoreArray((*[4]int64)(unsafe.Pointer(&four[2])))
	}
	archsimd.ClearAVXUpperBits()
	return n
}

// fourBins are a table's entries from bin on, a stride apart, set a lane at a time:
// four stores read back as one load would wait on each other
func fourBins(table *[LUTSize]uint64, bin, stride int) archsimd.Float64x4 {
	lo := archsimd.BroadcastUint64x2(table[bin&LUTMask]).SetElem(1, table[(bin+stride)&LUTMask])
	hi := archsimd.BroadcastUint64x2(table[(bin+2*stride)&LUTMask]).SetElem(1, table[(bin+3*stride)&LUTMask])
	return archsimd.Uint64x4{}.SetLo(lo).SetHi(hi).BitsToFloat64()
}

// flagBits is packFlags
func flagBits(flags []bool) uint64 {
	if len(flags) != 64 || !archsimd.X86.AVX2() {
		return packFlags(flags)
	}
	b := (*[2][32]uint8)(unsafe.Pointer(unsafe.SliceData(flags)))
	one := archsimd.BroadcastUint8x32(1)
	lo := archsimd.LoadUint8x32Array(&b[0]).Equal(one).ToBits()
	hi := archsimd.LoadUint8x32Array(&b[1]).Equal(one).ToBits()
	archsimd.ClearAVXUpperBits()
	return uint64(lo) | uint64(hi)<<32
}
