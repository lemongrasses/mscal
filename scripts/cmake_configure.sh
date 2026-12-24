#!/bin/bash
# cmake with these arguments (a configure), again when nothing but a download broke: three tries, 5 s apart.
#
#   scripts/cmake_configure.sh --preset <preset> [cmake arguments...]
#
# CMake itself tries a broken download again for some errors only: 4.4 also after a time limit, 3.22 not, and neither of
# them when the system gave the connection up. Any other error, and a file with a wrong sha256, ends at once with cmake's
# exit status. Used by scripts/dev.sh and scripts/cross_check.sh; scripts/ci_local.sh
# puts the lines "a download broke ..." into its summary.
set -uo pipefail
log="$(mktemp)" || exit 2
trap 'rm -f "$log"' EXIT
for try in 1 2 3; do
  cmake "$@" 2>&1 | tee "$log"
  rc=${PIPESTATUS[0]}
  if [ "$rc" = 0 ] || ! grep -q 'Each download failed' "$log" || grep -q 'does not match expected' "$log"; then exit "$rc"; fi
  what="$(sed -n "s/^ *error: downloading '\(.*\)' failed.*/\1/p" "$log" | sort -u | tr '\n' ' ')"
  [ "$try" = 3 ] || { echo "a download broke, configuring again (try $((try + 1)) of 3): $what"; sleep "${MSCAL_DOWNLOAD_WAIT_S:-5}"; }
done
echo "a download broke in all 3 tries: $what"
exit "$rc"
