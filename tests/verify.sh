#!/bin/sh
# Run from any directory. The first invocation downloads Virtual AGC.
set -eu
export LC_ALL=C
cd "$(dirname "$0")/.."
out="$PWD/target/yaagc"
commit=64b069088ee842b1852b6530ef4ce2d6e7e21cd4
cache="$out/upstream"
mkdir -p "$out"
if [ ! -d "$cache/.git" ]; then
    git init -q "$cache"
    git -C "$cache" remote add origin https://github.com/virtualagc/virtualagc.git
fi
if ! git -C "$cache" cat-file -e "$commit^{commit}" 2>/dev/null; then
    git -C "$cache" fetch --quiet --depth=1 --filter=blob:none origin "$commit"
fi
# Build from the pinned tree every time, regardless of working-tree edits.
work=$(mktemp -d "$out/build.XXXXXX")
trap 'rm -rf "$work"' EXIT
git -C "$cache" archive "$commit" Luminary099 yaYUL yaAGC Tools/oct2bin.c Tools/utils.c Tools/utils.h > "$work/src.tar"
tar -xf "$work/src.tar" -C "$work"
make -s -C "$work/yaYUL" cc=cc NVER='\"reference\"' CFLAGS=-fcommon
(cd "$work/Luminary099" && ../yaYUL/yaYUL MAIN.agc > "$out/listing.txt")
image="$work/Luminary099/MAIN.agc.bin"
cc -O2 -DMAIN_PROGRAM -DNVER='"reference"' "$work/Tools/oct2bin.c" "$work/Tools/utils.c" -lm -o "$work/oct2bin"
(cd "$work" && ./oct2bin < Luminary099/AP11ROPE.binsource)
cmp "$image" "$work/oct2bin.bin"
echo "Luminary 099 image agrees byte for byte with AP11ROPE."
a="$work/yaAGC"
cc -O2 -I"$a" -DNVER='"reference"' -DINSTALLDIR='"/tmp"' tests/reference.c \
    "$a/agc_engine.c" "$a/agc_engine_init.c" "$a/agc_utilities.c" \
    "$a/NullAPI.c" "$a/rfopen.c" -lm -o "$work/record"
"$work/record" "$image" < /dev/null > "$out/reference.txt"
diff -u tests/yaagc/reference.txt "$out/reference.txt"
"$work/record" "$image" --replay < tests/yaagc/navigation.txt > "$out/descent.txt"
diff -u tests/yaagc/descent.txt "$out/descent.txt"
echo "Reproduced the saved routine outputs and the entire guidance trace."
"$work/record" "$image" --trig > "$out/trig.txt"
AGC_TRIG="$out/trig.txt" AGC_RECORDER="$work/record" AGC_IMAGE="$image" \
    cargo test --offline --locked -- --nocapture
