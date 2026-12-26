#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
cd "$(dirname "$0")/.."
for suite in test/check_acquisition.sh test/check_media.sh test/sbc_host/run.sh; do
  echo "Running $suite"
  sh "$suite"
done
