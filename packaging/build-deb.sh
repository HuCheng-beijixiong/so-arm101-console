#!/usr/bin/env bash
# Build so-arm101-console_<VERSION>_amd64.deb (bundles a venv with numpy + opencv-python-headless).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VERSION="$(tr -d '[:space:]' < "$ROOT/VERSION")"
OUT="${1:-$ROOT/dist}"
STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
chmod 755 "$STAGE"
mkdir -p "$STAGE/DEBIAN" "$STAGE/opt/so-arm101-console"
cp -a "$ROOT/packaging/deb/DEBIAN/." "$STAGE/DEBIAN/"
cp -a "$ROOT/packaging/deb/usr" "$STAGE/usr"
cp "$ROOT/VERSION" "$ROOT/requirements.txt" "$ROOT/icon.png" "$STAGE/opt/so-arm101-console/"
mkdir -p "$STAGE/opt/so-arm101-console/harness"
tar -C "$ROOT/harness" --exclude="__pycache__" --exclude="logs" --exclude=".env" --exclude="*.bak*" --exclude="*.log" -cf - . | tar -C "$STAGE/opt/so-arm101-console/harness" -xf -
python3 -m venv "$STAGE/opt/so-arm101-console/venv"
"$STAGE/opt/so-arm101-console/venv/bin/pip" install --no-cache-dir --upgrade pip >/dev/null
"$STAGE/opt/so-arm101-console/venv/bin/pip" install --no-cache-dir -r "$ROOT/requirements.txt"
find "$STAGE" -name '__pycache__' -type d -prune -exec rm -rf {} +
sed -i "s/^Version:.*/Version: $VERSION/" "$STAGE/DEBIAN/control"
chmod 755 "$STAGE/usr/bin/so-arm101-console"
mkdir -p "$OUT"
dpkg-deb --root-owner-group --build "$STAGE" "$OUT/so-arm101-console_${VERSION}_amd64.deb"
