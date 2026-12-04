#!/usr/bin/env bash
# Export the printable parts (stl/, and STEP copies in step/) and the pictures (img/).
#   ./export.sh            (OPENSCAD=/path/to/openscad, PYTHON=/path/to/python to override)
set -eu
cd "$(dirname "$0")"
OPENSCAD=${OPENSCAD:-openscad}
command -v "$OPENSCAD" >/dev/null 2>&1 || OPENSCAD="/c/Program Files/OpenSCAD/openscad.com"
mkdir -p stl img

for p in base lid plunger insert_test; do
    out=$("$OPENSCAD" -o "stl/$p.stl" -D "part=\"$p\"" front_unit_pi5.scad 2>&1)
    echo "$out" | grep -E "^ECHO" | sort -u || true
    if echo "$out" | grep -q "Simple: *yes"; then echo "stl/$p.stl ok"
    else echo "stl/$p.stl NOT a clean solid"; echo "$out" | grep -iE "warn|error"; exit 1; fi
done

# STEP copies of the STLs, for CAD programs (OpenSCAD can't write STEP):
# ../tools/stl2step.py, which needs OCP (pip install cadquery-ocp).
PYTHON=${PYTHON:-python}
if "$PYTHON" -c "import OCP" 2>/dev/null; then
    mkdir -p step
    for p in base lid plunger insert_test; do
        out=$("$PYTHON" ../tools/stl2step.py "stl/$p.stl" "step/$p.step")   # OCCT's transfer log is dropped
        echo "$out" | grep "step:"
    done
else
    echo "step/ skipped: no OCP in $PYTHON (pip install cadquery-ocp, or set PYTHON)"
fi

# --camera=eye x,y,z,centre x,y,z
img() {
    "$OPENSCAD" -o "img/$1.png" --imgsize=1400,1000 --colorscheme=Tomorrow \
        --camera="$2" ${4:-} -D "part=\"$3\"" front_unit_pi5.scad >/dev/null 2>&1
    echo "img/$1.png"
}
img assembly "-110,-230,260,77,35,50" assembly
img open     "60,-60,300,77,35,30" open
img bottom   "-100,-200,-170,77,35,20" assembly
img section  "-150,35,45,77,35,45" section --projection=o
