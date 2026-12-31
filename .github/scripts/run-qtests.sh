#!/bin/sh
# Run every tests/qtest/ingenic-*-test in BUILD_DIR against its
# qemu-system-mipsel and every tests/qtest/sigmastar-*-test against its
# qemu-system-aarch64, the binary chosen by the test's prefix, JOBS at a
# time, each under a TIMEOUT-second limit. A family whose binary is not in
# BUILD_DIR is skipped, and the summary says so.
# Per-test logs go to LOGS; exits 1 and names the tests if any failed.
# TESTS and SKIP, extended regular expressions, choose among them by name.
# usage: run-qtests.sh BUILD_DIR LOGS
set -u
build=$(cd "$1" && pwd)
logs=$2
: "${JOBS:=$(nproc)}"
: "${TIMEOUT:=600}"
mkdir -p "$logs"
logs=$(cd "$logs" && pwd)
export build logs TIMEOUT

# each family's test prefix and the binary its tests run against
families="ingenic:qemu-system-mipsel sigmastar:qemu-system-aarch64"

# the test sources are the list, so a new test needs no edit here
names=
ran=
skipped=
for f in $families; do
  fam=${f%%:*}
  bin=${f#*:}
  if [ ! -x "$build/$bin" ]; then
    skipped="$skipped $fam ($bin not built)"
    continue
  fi
  n=$(cd "$(dirname "$0")/../../tests/qtest" &&
      for t in "$fam"-*-test.c; do [ -e "$t" ] && echo "${t%.c}"; done |
        grep -E "${TESTS:-.}" | grep -vE "${SKIP:-^$}")
  [ -n "$n" ] || continue
  names="$names $n"
  ran="$ran, $fam $(echo "$n" | wc -w) against $bin"
done
# shellcheck disable=SC2086 # test names have no blanks
set -- $names
if [ $# -eq 0 ]; then
  echo "no test matches, skipped:${skipped:- none}"
  exit 1
fi

# shellcheck disable=SC2046 # one ninja target per test
(cd "$build" && ninja $(for t in "$@"; do echo "tests/qtest/$t"; done)) ||
  exit 1

# the binary a test runs against, by its prefix
bin_of() {
  for f in $families; do
    case $1 in "${f%%:*}"-*) echo "$build/${f#*:}"; return ;; esac
  done
}

rm -f "$logs"/*.fail "$logs"/*.first.log
flaky=
# shellcheck disable=SC2016 # expanded by the inner shell
for t in "$@"; do echo "$(bin_of "$t") $t"; done |
xargs -P "$JOBS" -n 2 sh -c '
  s=$(date +%s)
  QTEST_QEMU_BINARY=$1 timeout "$TIMEOUT" "$build/tests/qtest/$2" --tap -k \
    > "$logs/$2.log" 2>&1
  rc=$?
  echo "$rc $(($(date +%s) - s))s $2"
  [ "$rc" -eq 0 ] || echo "$rc" > "$logs/$2.fail"
' sh
# a failure gets one more try alone, off the loaded parallel pass; a test
# that passes then is reported as a flake, the first log kept as .first.log
for f in "$logs"/*.fail; do
  [ -e "$f" ] || continue
  t=$(basename "$f" .fail)
  first=$(cat "$f")
  mv "$logs/$t.log" "$logs/$t.first.log"
  echo "RERUN $t (first run exit $first)"
  if QTEST_QEMU_BINARY=$(bin_of "$t") timeout "$TIMEOUT" \
       "$build/tests/qtest/$t" --tap -k > "$logs/$t.log" 2>&1; then
    rm "$f"
    echo "FLAKE $t: failed the parallel run (exit $first), passed alone"
    flaky="$flaky $t"
  fi
done

n=0
for f in "$logs"/*.fail; do [ -e "$f" ] && n=$((n + 1)); done
if [ "$n" -ne 0 ]; then
  echo "FAILED ($n):"
  for f in "$logs"/*.fail; do basename "$f" .fail; done
  exit 1
fi
[ -z "$flaky" ] || echo "flaky, needed a rerun:$flaky"
[ -z "$skipped" ] || echo "skipped:$skipped"
echo "all $# qtests passed (${ran#, })"
