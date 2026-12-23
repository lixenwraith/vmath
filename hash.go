package vmath

import "math/bits"

// Hash64 is a running 64-bit hash fixed across platforms and processes. A word
// folds in with one multiply, rotate and multiply, so eight bytes cost what one
// costs FNV-1a; Sum64 avalanches the state, and only a sum is a hash to compare.
type Hash64 uint64

// The xxHash64 primes, which this hash's round and avalanche are.
const (
	hashPrime1 = 0x9E3779B185EBCA87
	hashPrime2 = 0xC2B2AE3D27D4EB4F
	hashPrime3 = 0x165667B19E3779F9
	hashPrime5 = 0x27D4EB2F165667C5
)

// NewHash64 is the empty hash.
func NewHash64() Hash64 { return hashPrime5 }

// Word folds one word in.
func (h Hash64) Word(v uint64) Hash64 {
	return Hash64(bits.RotateLeft64(uint64(h)+v*hashPrime2, 31) * hashPrime1)
}

// Bytes folds b in a word at a time, a short tail as one word, then the length,
// so two sequences folded in turn cannot meet where one ends and the next begins.
func (h Hash64) Bytes(b []byte) Hash64 {
	n := uint64(len(b))
	for ; len(b) >= 8; b = b[8:] {
		h = h.Word(uint64(b[0]) | uint64(b[1])<<8 | uint64(b[2])<<16 | uint64(b[3])<<24 |
			uint64(b[4])<<32 | uint64(b[5])<<40 | uint64(b[6])<<48 | uint64(b[7])<<56)
	}
	// The tail is little-endian too, by reads that overlap where it holds fewer
	// bytes than they take: one read twice lands on itself
	if t := len(b); t >= 4 {
		h = h.Word(load32(b) | load32(b[t-4:])<<(8*(t-4)))
	} else if t > 0 {
		h = h.Word(uint64(b[0]) | uint64(b[t/2])<<(8*(t/2)) | uint64(b[t-1])<<(8*(t-1)))
	}
	return h.Word(n)
}

// Text folds s in as Bytes folds its bytes, without copying it: Bytes neither keeps
// nor writes them, so the conversion is free.
func (h Hash64) Text(s string) Hash64 { return h.Bytes([]byte(s)) }

// Sum64 avalanches the state, so every folded bit reaches every bit of the result.
func (h Hash64) Sum64() uint64 {
	x := uint64(h)
	x ^= x >> 33
	x *= hashPrime2
	x ^= x >> 29
	x *= hashPrime3
	x ^= x >> 32
	return x
}

// load32 is b's first four bytes, little-endian.
func load32(b []byte) uint64 {
	return uint64(uint32(b[0]) | uint32(b[1])<<8 | uint32(b[2])<<16 | uint32(b[3])<<24)
}
