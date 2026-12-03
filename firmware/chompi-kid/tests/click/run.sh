#!/bin/sh
# Host click test for KidEngine.h (no Daisy needed). Builds the engine with
# a host g++ against tiny daisy/fatfs stubs and prints the largest
# sample-to-sample jump (a click) for a note onset, a retriggered key,
# key mashing and the end of a one-shot, plus the level of a mic recording
# over its first second. Run from anywhere: sh firmware/chompi-kid/tests/click/run.sh
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SRC="$HERE/../../code/src"
SP="$HERE/../../../chompi-wave/code/libs/DaisySP/Source"
TMP=$(mktemp -d)
cp -r "$SRC" "$TMP/src"
# size_t is 64-bit on the host, so Warble's SetDelay(10u) is ambiguous there.
sed -i 's/SetDelay(10u)/SetDelay((size_t)10)/' "$TMP/src/Warble.h"
for f in Utility/dcblock Effects/reverbsc; do
    g++ -O2 -c -I"$SP" -I"$SP/Utility" "$SP/$f.cpp" -o "$TMP/$(basename $f).o"
done
g++ -O2 -std=c++17 -w -I"$HERE/stubs" -I"$TMP/src" -I"$SP" -I"$SP/Utility" \
    "$HERE/test_click.cpp" "$TMP"/*.o -o "$TMP/test_click"
"$TMP/test_click"
rm -rf "$TMP"
