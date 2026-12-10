#!/bin/sh
set -eu
source_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
destination=${DESTDIR:-}
install -d -m 755 "$destination/opt/armfarm-control-view" "$destination/usr/local/bin"
install -m 644 "$source_dir/arm_control.py" "$source_dir/control_view.py" "$destination/opt/armfarm-control-view/"
install -m 755 "$source_dir/arm-control" "$destination/usr/local/bin/arm-control"
