#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
review_dir=${TENFOLD_REVIEW_DIR:-"$HOME/Movies/Tenfold"}
mkdir -p .build "$review_dir"
review_dir=$(cd "$review_dir" && pwd -P)
case "$review_dir/" in
    "$(pwd -P)/"*) echo "Choose a TENFOLD_REVIEW_DIR outside the repository." >&2; exit 2 ;;
esac
Tools/strikes.sh > "$review_dir/Strikes-after.txt"
cat "$review_dir/Strikes-after.txt"
clang -std=gnu11 -O3 -Wall -Wextra -ISources/RCPhysics/include Sources/RCPhysics/*.c Tools/audit.c -o .build/audit
.build/audit > "$review_dir/Overlap-audit.txt"
cat "$review_dir/Overlap-audit.txt"
clang -std=gnu11 -O3 -Wall -Wextra -ISources/RCPhysics/include Sources/RCPhysics/*.c Tools/fields.c -o .build/fields
.build/fields > "$review_dir/All-builds.txt"
swift test
Tools/bundle.sh
status=0
.build/release/Tenfold --mesh-audit "$review_dir/Crossings.json" > "$review_dir/Full-audit.txt" || status=$?
cat "$review_dir/Full-audit.txt"
# A crossing fails the audit. Render the evidence before returning that failure.
if [ "$status" -le 1 ] && [ -f "$review_dir/Crossings.json" ]; then
    .build/release/Tenfold --inspect "$review_dir"
fi
if [ "$status" -ne 0 ]; then exit "$status"; fi
.build/release/Tenfold --export "$review_dir" --catalog --movies
