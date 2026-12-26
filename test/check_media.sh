#!/bin/sh
# SPDX-License-Identifier: MIT
# Portable reference and policy checks. Run e0_sliced_test on the S3 too
# to exercise the Xtensa instructions before starting the radio.
set -eu
CC=${CC:-cc}
CXX=${CXX:-c++}
cd "$(dirname "$0")/.."
out=$(mktemp -d "${TMPDIR:-/tmp}/s3bt.XXXXXX")
trap 'rm -rf "$out"' EXIT
"$CC" -std=c11 -O2 -Ibaseband test/e0_sliced_test.c baseband/br_crypto.c -o "$out/e0"
"$out/e0"
"$CC" -std=c11 -O2 -Ibaseband test/whitening_test.c baseband/br_air.c baseband/br_proto.c -o "$out/whitening"
"$out/whitening"
"$CC" -std=c11 -O2 -Wall -Wextra -Ibaseband -Ihost -Iradio test/dh5_test.c baseband/br_air.c baseband/br_proto.c -o "$out/dh5"
"$out/dh5"
"$CXX" -std=c++17 -O2 -Ihost -Ibaseband -c host/br_lmp.cpp -o "$out/lmp.o"
"$CC" -std=c11 -O2 -Ibaseband -c baseband/br_crypto.c -o "$out/crypto.o"
for unit in lmp_slots name_request; do
  "$CC" -std=c11 -O2 -Wall -Wextra -Ihost -Ibaseband -c "test/${unit}_test.c" -o "$out/$unit.o"
  "$CXX" "$out/$unit.o" "$out/lmp.o" "$out/crypto.o" -o "$out/$unit"
  "$out/$unit"
done
"$CC" -std=c11 -O2 -Ihost test/budget_test.c -o "$out/budget"
"$out/budget"
"$CC" -std=c11 -O2 -Wall -Wextra -Iradio test/media_map_test.c -o "$out/map"
"$out/map"
"$CC" -std=c11 -O2 -Wall -Wextra -Werror -Iradio test/move_gate_test.c -o "$out/move_gate"
"$out/move_gate"
for unit in media_writer empty_reply; do
  "$CC" -std=c11 -O2 -Ibaseband "test/${unit}_test.c" baseband/br_air.c baseband/br_proto.c -o "$out/$unit"
  "$out/$unit"
done
for unit in player lead_history conceal; do
  "$CC" -std=c11 -O2 -Wall -Wextra -Itest/player_stubs -Iinclude -Iradio -Ipcm -Ihost \
    "test/${unit}_test.c" radio/player.c pcm/resample.c -lm -o "$out/$unit"
  "$out/$unit"
done
"$CXX" -std=c++17 -O2 -Ihost -Iinclude -c host/br_l2cap_avdtp.cpp -o "$out/upper.o"
for unit in initiator media_sdu; do
  "$CC" -std=c11 -O2 -Ihost -Iinclude -c "test/${unit}_test.c" -o "$out/$unit.o"
  "$CXX" "$out/$unit.o" "$out/upper.o" -o "$out/$unit"
  "$out/$unit"
done
for unit in quality sdu_fill; do
  "$CC" -std=c11 -O2 -Ihost -Iinclude "test/${unit}_test.c" -o "$out/$unit"
  "$out/$unit"
done
"$CC" -std=c11 -O2 -Ipcm test/resample_test.c pcm/resample.c -lm -o "$out/resample"
"$out/resample"
