#!/usr/bin/env bash
# Clearance check: every printed part against every bought part (and the
# bought parts against each other) must not overlap. Each pair renders the
# intersection; OpenSCAD reports an empty top-level object (or one with no
# facets, where two faces only touch) when they don't.
# The layout asserts in front_unit_pi5.scad (FPC length, Dupont room, gland fit) run too.
#
#   ./check.sh            (OPENSCAD=/path/to/openscad to override)
set -u
cd "$(dirname "$0")"
OPENSCAD=${OPENSCAD:-openscad}
command -v "$OPENSCAD" >/dev/null 2>&1 || OPENSCAD="/c/Program Files/OpenSCAD/openscad.com"

pairs="base:cam base:tm171 base:tfluna base:pi base:fan base:glands base:plunger base:dupont base:tmdupont base:fpc
lid:pi lid:dupont lid:tmdupont lid:fan lid:glands lid:fpc lid:tm171
pi:cam pi:tm171 pi:tfluna pi:fan pi:glands pi:plunger pi:tmdupont pi:fpc
fan:cam fan:tfluna fan:tm171 fan:glands fan:dupont fan:fpc
cam:tm171 cam:tfluna cam:fpc tfluna:tm171 tfluna:fpc
glands:plunger glands:tm171 glands:tmdupont glands:fpc dupont:fpc tmdupont:fpc"
tmp=$(mktemp -d)
fail=0
for p in $pairs; do
    a=${p%%:*}; b=${p##*:}
    out=$("$OPENSCAD" -o "$tmp/$a-$b.stl" -D "part=\"check\"" -D "check_a=\"$a\"" -D "check_b=\"$b\"" front_unit_pi5.scad 2>&1)
    if echo "$out" | grep -q "Assertion"; then
        echo "FAIL $a / $b: assertion"; echo "$out" | grep Assertion; fail=1
    elif echo "$out" | grep -qE "top level object is empty|Facets: +0$"; then
        echo "ok   $a / $b"
    else
        echo "FAIL $a / $b overlap"; fail=1
    fi
done
rm -rf "$tmp"
exit $fail
