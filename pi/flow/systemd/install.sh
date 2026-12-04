#!/bin/sh
# Installs and starts the flow service (flow.service) for the user running
# this script, with the repo this script is in. Build pi/flow first.
#   sh pi/flow/systemd/install.sh
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
user=$(id -un)
[ -x "$repo/pi/flow/build/flow" ] || { echo "build pi/flow first: $repo/pi/flow/build/flow missing" >&2; exit 1; }
sed -e "s|@USER@|$user|g" -e "s|@REPO@|$repo|g" "$here/flow.service" | sudo tee /etc/systemd/system/flow.service >/dev/null
[ -e /etc/default/flow ] || sudo cp "$here/flow.default" /etc/default/flow
sudo systemctl daemon-reload
sudo systemctl enable flow.service
sudo systemctl restart flow.service
systemctl --no-pager --lines=5 status flow.service || true
