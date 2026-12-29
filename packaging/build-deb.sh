#!/usr/bin/env bash
# Build so-arm101-console_<VERSION>_amd64.deb
#
# The package does NOT ship a prebuilt venv (a venv is tied to the exact Python
# it was built with, so a venv built on Python 3.12 breaks on Ubuntu 22.04's
# Python 3.10). Instead it ships an offline wheelhouse for CPython 3.10-3.14 and
# the postinst script creates /opt/so-arm101-console/venv with the target
# machine's own python3.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VERSION="$(tr -d '[:space:]' < "$ROOT/VERSION")"
OUT="${1:-$ROOT/dist}"
PY="${PYTHON:-python3}"
STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
chmod 755 "$STAGE"
APP="$STAGE/opt/so-arm101-console"
mkdir -p "$STAGE/DEBIAN" "$APP/harness" "$APP/wheels"
cp -a "$ROOT/packaging/deb/DEBIAN/." "$STAGE/DEBIAN/"
cp -a "$ROOT/packaging/deb/usr" "$STAGE/usr"
cp "$ROOT/VERSION" "$ROOT/requirements.txt" "$ROOT/icon.png" "$APP/"
tar -C "$ROOT/harness" --exclude="__pycache__" --exclude="logs" --exclude=".env" --exclude="*.bak*" --exclude="*.log" -cf - . | tar -C "$APP/harness" -xf -

# Offline wheelhouse (manylinux x86_64) for every supported CPython.
for v in 3.10 3.11 3.12 3.13 3.14; do
  "$PY" -m pip download --disable-pip-version-check --no-cache-dir -q \
    --only-binary=:all: --implementation cp --python-version "$v" \
    --platform manylinux2014_x86_64 --platform manylinux_2_17_x86_64 \
    --platform manylinux_2_27_x86_64 --platform manylinux_2_28_x86_64 \
    --platform manylinux_2_31_x86_64 --platform manylinux_2_34_x86_64 \
    -d "$APP/wheels" -r "$ROOT/requirements.txt"
done
ls -1 "$APP/wheels"

find "$STAGE" -name '__pycache__' -type d -prune -exec rm -rf {} +
sed -i "s/^Version:.*/Version: $VERSION/" "$STAGE/DEBIAN/control"
SIZE_KB="$(du -sk "$STAGE/opt" "$STAGE/usr" | awk '{s+=$1} END {print s}')"
sed -i "s/^Installed-Size:.*/Installed-Size: $SIZE_KB/" "$STAGE/DEBIAN/control"
chmod 755 "$STAGE/usr/bin/so-arm101-console" "$STAGE/DEBIAN/postinst" "$STAGE/DEBIAN/prerm" "$STAGE/DEBIAN/postrm"
mkdir -p "$OUT"
dpkg-deb --root-owner-group --build "$STAGE" "$OUT/so-arm101-console_${VERSION}_amd64.deb"
