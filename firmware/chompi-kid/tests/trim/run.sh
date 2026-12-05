#!/bin/sh
# Host trim test for KidEngine.h (no Daisy needed); uses the click test's
# stubs. Run from anywhere: sh firmware/chompi-kid/tests/trim/run.sh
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
g++ -O2 -std=c++17 -w -I"$HERE/../click/stubs" -I"$TMP/src" -I"$SP" -I"$SP/Utility" \
    "$HERE/test_trim.cpp" "$TMP"/*.o -o "$TMP/test_trim"
"$TMP/test_trim"
rm -rf "$TMP"
