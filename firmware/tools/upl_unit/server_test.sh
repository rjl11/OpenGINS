#!/bin/sh
# core/upl/ against the real log server (OpenGINS-server, in containers of
# its own that are removed afterwards). From the repo root, on Linux:
#   ENGINE="sudo docker" sh firmware/tools/upl_unit/server_test.sh faults|kill [SERVER_DIR]
# faults: 200 files, 20 % of the exchanges lost, cut, spoiled or forged.
# kill:   12 bigger ones while the server's services are killed at random.
# The two can run side by side. Then every file on the server must be byte for
# byte what is on the "card".
set -eu
MODE=$1
SRV=$(cd "${2:-../../OpenGINS-server}" && pwd)
ENGINE=${ENGINE:-docker}
W=$(mktemp -d)
P=upl-$MODE
[ "$MODE" = kill ] && PORT=18190 || PORT=18180
printf 'API_BIND=127.0.0.1\nAPI_PORT=%s\nGRAFANA_PORT=%s\n' $PORT $((PORT + 10000)) >"$W/env"
dc() { $ENGINE compose --project-directory "$SRV" --env-file "$W/env" -p "$P" "$@"; }
sql() { dc exec -T db psql -U opengins -Atqc "$1"; }
fail() { echo "FAIL $MODE: $*" >&2; exit 1; }
cleanup() { rc=$?; dc --profile test --profile tools down -v >/dev/null 2>&1 || true; rm -rf "$W"; exit $rc; }
trap cleanup EXIT

C=firmware/core
gcc -O1 -g -fsanitize=address,undefined -Wall -Wextra -I $C/upl -I $C -I $C/port -I firmware/tools/host -I common -I $C/drivers/um980 \
    firmware/tools/upl_unit/upl_unit.c $C/upl/upl_*.c $C/log_end.c $C/log_rec.c -o "$W/upl_unit"

[ -f "$SRV/secrets/master_key" ] || fail "run init.sh in $SRV first"
dc up -d --build --wait >"$W/start" 2>&1 || { tail -20 "$W/start"; fail start; }
ID=00000000000000f1
KEY=$(dc run --rm -T admin unit-add $ID "$MODE" 2>/dev/null | tr -d '\r')
mkdir "$W/card" "$W/py"
# The generator is the server's; it finds the record tool beside it.
cp "$SRV"/opengins_server/*.py "$SRV/vendor/field_log.py" "$W/py/"
mkdir "$W/py/opengins_server" && mv "$W"/py/*.py "$W/py/opengins_server/"
[ "$MODE" = kill ] && GEN="range(1, 7), 50, True" || GEN="range(1, 101), 40, False"
PYTHONPATH="$W/py" python3 -c "
from opengins_server import loggen
nums, s, imu = $GEN
for n in nums:
    loggen.drive('$W/card', n, s + n % 7, 1450000000 + n * 100, n, imu)
    loggen.drive('$W/card', n, s + n % 7, 1450000000 + n * 100, n, False, True)
" || fail generate
FILES=$(ls "$W/card" | wc -l)

unit() { "$W/upl_unit" 127.0.0.1 $PORT $ID "$KEY" "$W/card" 51a10001 --all --speed 20 "$@"; }
if [ "$MODE" = faults ]; then
    unit --faults 0.2 --for 60
else
    unit --faults 0.05 --rate 500 --for 150 >"$W/log" 2>&1 &
    pid=$!
    n=0
    while kill -0 $pid 2>/dev/null; do
        case $((n % 3)) in 0) s=ingest ;; 1) s=db ;; *) s=proxy ;; esac
        # Not through compose: that waits for the health of the others.
        $ENGINE kill "$P-$s-1" >/dev/null 2>&1 || true
        $ENGINE start "$P-$s-1" >/dev/null 2>&1 || true
        n=$((n + 1))
        sleep 3
    done
    wait $pid || { cat "$W/log"; fail "not done"; }
    cat "$W/log"
    echo "$n kills"
    [ $n -ge 15 ] || fail "too few kills to test anything"
fi
i=0
until sql "SELECT 1" >/dev/null 2>&1; do i=$((i + 1)); [ $i -lt 60 ] || fail db; sleep 0.5; done
sql "SELECT name || ' ' || sha256 FROM files WHERE complete ORDER BY name" >"$W/server"
(cd "$W/card" && sha256sum -- *.BIN | awk '{print $2 " " $1}' | sort) >"$W/unit"
[ "$(wc -l <"$W/server")" = "$FILES" ] || fail "$(wc -l <"$W/server") of $FILES files"
sort "$W/server" | cmp - "$W/unit" || fail "contents"
echo "ok: $MODE, $FILES files the same on the server"
