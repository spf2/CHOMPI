#!/bin/sh
# Settings save on the firmware's real FatFS over a RAM card (no Daisy needed).
# Run: sh firmware/chompi-kid/tests/sdcard/run.sh
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SRC="$HERE/../../code/src"
LD="$HERE/../../../chompi-wave/code/libs/libDaisy"
FF="$LD/Middlewares/Third_Party/FatFs/src"
SP="$HERE/../../../chompi-wave/code/libs/DaisySP/Source"
TMP=$(mktemp -d)
cp -r "$SRC" "$TMP/src"
sed -i 's/SetDelay(10u)/SetDelay((size_t)10)/' "$TMP/src/Warble.h"
for f in Utility/dcblock Effects/reverbsc; do
    g++ -O2 -c -I"$SP" -I"$SP/Utility" "$SP/$f.cpp" -o "$TMP/$(basename $f).o"
done
gcc -O2 -c -w -I"$HERE/stubs" -I"$LD/src/sys" -I"$FF" "$FF/ff.c" -o "$TMP/ff.o"
gcc -O2 -c -w -I"$HERE/stubs" -I"$LD/src/sys" -I"$FF" "$FF/option/unicode.c" -o "$TMP/unicode.o"
g++ -O2 -std=c++17 -w -I"$HERE/stubs" -I"$LD/src/sys" -I"$FF" -I"$HERE/../meta/stubs" -I"$TMP/src" -I"$SP" -I"$SP/Utility" \
    "$HERE/test_sdcard.cpp" "$HERE/ramdisk.cpp" "$TMP"/*.o -o "$TMP/test_sdcard"
"$TMP/test_sdcard"
# The page test: KidPage with host stand-ins for the LEDs and hardware.
rm "$TMP/src/hardware.h" "$TMP/src/temp_led_stuff.h"
g++ -O2 -std=c++17 -w -I"$HERE/pagestubs" -I"$HERE/stubs" -I"$LD/src/sys" -I"$FF" -I"$HERE/../meta/stubs" -I"$TMP/src" -I"$SP" -I"$SP/Utility" \
    "$HERE/test_page.cpp" "$HERE/ramdisk.cpp" "$TMP"/*.o -o "$TMP/test_page"
"$TMP/test_page"
# The Dec 4 controls, through the page.
g++ -O2 -std=c++17 -w -I"$HERE/pagestubs" -I"$HERE/stubs" -I"$LD/src/sys" -I"$FF" -I"$HERE/../meta/stubs" -I"$TMP/src" -I"$SP" -I"$SP/Utility" \
    "$HERE/test_controls.cpp" "$HERE/ramdisk.cpp" "$TMP"/*.o -o "$TMP/test_controls"
"$TMP/test_controls"
rm -rf "$TMP"
