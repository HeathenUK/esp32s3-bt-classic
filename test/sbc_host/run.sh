#!/bin/sh
# SPDX-License-Identifier: MIT
# Compare the S3 encoder with Bluedroid and the filter with a double-precision reference.
set -eu
cd "$(dirname "$0")"
CC=${CC:-cc}
out=$(mktemp -d "${TMPDIR:-/tmp}/s3bt.XXXXXX")
trap 'rm -rf "$out"' EXIT
sbc=../../sbc

# Match the S3's 32-bit long without modifying the original headers.
cp -R "$sbc/encoder/include" "$out/include"
sed 's/^typedef long SINT32;/typedef int SINT32;/' "$sbc/encoder/include/sbc_types.h" > "$out/include/sbc_types.h"

compile_sbc() {
  "$CC" -O2 -std=gnu11 -include stubs/s3bt_mem.h -Istubs -I"$sbc" -I"$sbc/sbc_port" \
    -I../../host -I"$out/include" "$@"
}

# Keep the original analysis function alongside the S3 version for comparison.
mkdir "$out/common"
for src in "$sbc"/encoder/srce/*.c; do
  name=$(basename "$src" .c)
  set -- -DSbcAnalysisFilter8=__wrap_SbcAnalysisFilter8
  case "$name" in
    sbc_analysis) set -- -DSbcAnalysisFilter8=__real_SbcAnalysisFilter8 ;;
    sbc_dct) set -- "$@" -include "$sbc/sbc_cosine.h" ;;
    sbc_packing) set -- "$@" -DEncPacking=s3bt_sbc_vendor_packing ;;
  esac
  compile_sbc "$@" -c "$src" -o "$out/common/$name.o"
done
compile_sbc -c ../../host/sbc_enc.c -o "$out/common/sbc_enc.o"
for name in sbc_joint sbc_pack8 sbc_bandmajor sbc_volume; do
  compile_sbc -DSbcAnalysisFilter8=__wrap_SbcAnalysisFilter8 -c "$sbc/$name.c" -o "$out/common/$name.o"
done
for filter in fast exact; do
  set -- -DSbcAnalysisFilter8=__wrap_SbcAnalysisFilter8
  if [ "$filter" = exact ]; then set -- "$@" -DS3BT_REFERENCE_FILTER; fi
  compile_sbc "$@" -c "$sbc/sbc_filter.c" -o "$out/$filter.o"
  compile_sbc main.c sbc_filter_test.c "$out/common/"*.o "$out/$filter.o" -lm -o "$out/check"
  echo "$filter analysis"
  "$out/check"
done

compile_sbc -DCONFIG_S3BT_SBC_SILENCE_CACHE=1 -DREUSE_STANDALONE \
  "$sbc/fixed_sbc.c" reuse_test.c "$out/common/"*.o "$out/fast.o" -lm -o "$out/reuse"
"$out/reuse"
