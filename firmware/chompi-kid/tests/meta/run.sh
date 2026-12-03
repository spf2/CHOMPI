#!/bin/sh
# Host metadata round-trip test for KidEngine.h (no Daisy needed); in-memory card in
# tests/meta/stubs. Run: sh firmware/chompi-kid/tests/meta/run.sh
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SRC="$HERE/../../code/src"
SP="$HERE/../../../chompi-wave/code/libs/DaisySP/Source"
TMP=$(mktemp -d)
cp -r "$SRC" "$TMP/src"
sed -i 's/SetDelay(10u)/SetDelay((size_t)10)/' "$TMP/src/Warble.h"
for f in Utility/dcblock Effects/reverbsc; do
    g++ -O2 -c -I"$SP" -I"$SP/Utility" "$SP/$f.cpp" -o "$TMP/$(basename $f).o"
done
g++ -O2 -std=c++17 -w -I"$HERE/../meta/stubs" -I"$TMP/src" -I"$SP" -I"$SP/Utility" \
    "$HERE/test_meta.cpp" "$TMP"/*.o -o "$TMP/test_meta"
"$TMP/test_meta"
rm -rf "$TMP"
