#!/usr/bin/env bash
set -eo pipefail
export LC_ALL=C
here=$(dirname "$(realpath "$0")")
run=$(realpath "${1:?Pass a completed R1948 run directory}")
root=$(mktemp -d "$(dirname "$run")/checks-XXXXXX")
echo "Checks: $root"
test "$(cat "$run/exit")" = 0
(cd "$run"; sha256sum --quiet -c "$here/r1948.sha256")
node "$here/f06a/test_render_p3.js" "$run/p3.html"

prepare() {
    "$here/replay_r1948.sh" --prepare-only --bundle "$1" --output-root "$root/$2"
}

prepare "$run" verified
copy=$(find "$root/verified" -mindepth 1 -maxdepth 1 -type d)
test "$(cat "$copy/exit")" = 0
test ! -e "$copy/candidate"
chmod u+w "$copy/input/A"
printf 'corrupted' >> "$copy/input/A"
if prepare "$copy" corrupt > "$root/corrupt.log" 2>&1; then
    echo "Accepted a corrupted detection frame" >&2
    exit 1
fi
grep -F 'input/A: FAILED' "$root/corrupt.log"
mkdir "$root/missing-reference"
cp -r "$run/input" "$root/missing-reference/"
if prepare "$root/missing-reference" missing > "$root/missing.log" 2>&1; then
    echo "Accepted a bundle without scoring references" >&2
    exit 1
fi
grep -F 'reference/' "$root/missing.log"
(cd "$run"; sha256sum --quiet -c "$here/r1948.sha256")
echo "Read-only copy, corruption rejection and missing reference checks passed"
