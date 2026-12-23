package vmath

import "testing"

// TestHash64IsFixedAndFoldsSequencesApart: the sum of a given input is a promise
// every platform and process keeps, and two sequences folded in turn differ from
// their concatenation.
func TestHash64IsFixedAndFoldsSequencesApart(t *testing.T) {
	const want uint64 = 0xdcf2559ee7d0f0c9
	if got := NewHash64().Text("vif/manifest/row/1\x00").Word(7).Bytes([]byte("a row's bytes")).Sum64(); got != want {
		t.Fatalf("sum %#x, want %#x", got, want)
	}
	if NewHash64().Bytes([]byte("ab")).Bytes([]byte("c")).Sum64() == NewHash64().Bytes([]byte("abc")).Sum64() {
		t.Fatal("a boundary between two sequences folds like none")
	}
	if NewHash64().Word(0).Sum64() == NewHash64().Sum64() || NewHash64().Bytes(nil).Sum64() == NewHash64().Sum64() {
		t.Fatal("an empty fold leaves the hash as it was")
	}
}

// FuzzHash64FoldsLittleEndianWords: a string and its bytes fold as their words, eight
// bytes little-endian, the last short of its high ones, and then their length
func FuzzHash64FoldsLittleEndianWords(f *testing.F) {
	for _, s := range []string{"", "a", "0123456789abcdef0"} {
		f.Add(s)
	}
	f.Fuzz(func(t *testing.T, s string) {
		want, word := NewHash64(), uint64(0)
		for i := range len(s) {
			word |= uint64(s[i]) << (8 * (i % 8))
			if i%8 == 7 || i == len(s)-1 {
				want, word = want.Word(word), 0
			}
		}
		want = want.Word(uint64(len(s)))
		if text, bytes := NewHash64().Text(s), NewHash64().Bytes([]byte(s)); text != want || bytes != want {
			t.Fatalf("%q folds to %x and its bytes to %x, want %x", s, text, bytes, want)
		}
	})
}

var hashRow = []byte(`{"x":117,"y":42,"precise_x":117.21875,"precise_y":42.5,"vel_x":-0.75,"vel_y":0.125,"mass":1.5,"radius":0.5,"force_x":0,"force_y":0,"drag":0.02,"max_speed":4,"bounce":0.3,"phase":17}`)

func BenchmarkHash64Row(b *testing.B) {
	b.SetBytes(int64(len(hashRow)))
	var sink uint64
	for b.Loop() {
		sink += NewHash64().Bytes(hashRow).Sum64()
	}
	sinkI = int64(sink)
}

func BenchmarkFNVRow(b *testing.B) {
	b.SetBytes(int64(len(hashRow)))
	var sink uint64
	for b.Loop() {
		h := FNVOffset64
		for _, c := range hashRow {
			h ^= uint64(c)
			h *= FNVPrime64
		}
		sink += h
	}
	sinkI = int64(sink)
}
