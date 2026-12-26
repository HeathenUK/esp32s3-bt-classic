#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
CC=${CC:-cc}
cd "$(dirname "$0")/.."
tmp=$(mktemp -d "${TMPDIR:-/tmp}/s3bt.XXXXXX")
trap 'rm -rf "$tmp"' EXIT
for mode in AUTO STABLE LEGACY; do
  "$CC" -std=c11 -O2 -Wall -Wextra -Werror -DCONFIG_S3BT_${mode}_CLASSIC_ID=1 -Iradio test/identity_policy_test.c -o "$tmp/policy"
  "$tmp/policy"
done
echo "Address policies passed"
"$CC" -std=c11 -O3 -Ibaseband test/identity_test.c baseband/s3bt_identity.c baseband/br_air.c baseband/br_proto.c -o "$tmp/identity"
"$tmp/identity"
"$CC" -std=c11 -O2 -Iradio -Ibaseband test/page_plan_test.c baseband/br_hop.c baseband/br_air.c baseband/br_proto.c -o "$tmp/page"
"$tmp/page"
"$CC" -std=c11 -O2 -Itest/device_stubs -Itest/player_stubs \
    -Iradio -Iinclude -Ihost test/devices_test.c radio/devices.c radio/peer_codec.c -o "$tmp/devices"
"$tmp/devices"
"$tmp/devices" persistent
"$CC" -std=c11 -O2 -Ibaseband test/inq_carrier_test.c baseband/br_inq_carrier.c -o "$tmp/carrier"
"$tmp/carrier"
"$CC" -std=c11 -O2 -Iradio test/peer_codec_test.c radio/peer_codec.c -o "$tmp/codec"
"$tmp/codec"
"$CC" -std=c11 -O2 -Iradio test/page_backoff_test.c -o "$tmp/backoff"
"$tmp/backoff"
for external in 0 1; do
  "$CC" -std=c11 -O2 -Itest/event_stubs -Itest/player_stubs -Iinclude -Iradio \
    -DCONFIG_S3BT_MEM_LINK_PSRAM=$external -DCONFIG_S3BT_EVENT_QUEUE=16 \
    test/events_test.c radio/events.c -o "$tmp/events"
  "$tmp/events"
done
