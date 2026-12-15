#!/bin/sh
set -eu
cd "$(dirname "$0")"
pkg=$(sed -n 's/^Package: //p' DEBIAN/control)
ver=$(sed -n 's/^Version: //p' DEBIAN/control)
arch=$(sed -n 's/^Architecture: //p' DEBIAN/control)
bin=${CARGO_TARGET_DIR:-target}/aarch64-unknown-linux-musl/release/$pkg
[ -x "$bin" ] || { echo "build $pkg first: cargo build --release --target aarch64-unknown-linux-musl" >&2; exit 1; }
root=$(mktemp -d)
trap 'rm -rf "$root"' EXIT
chmod 0755 "$root"

install -d "$root/DEBIAN" \
  "$root/usr/share/APPLaunch/applications" \
  "$root/usr/share/APPLaunch/bin" \
  "$root/usr/share/APPLaunch/share/images" \
  "$root/usr/share/doc/$pkg"
install -m 0644 DEBIAN/control "$root/DEBIAN/control"
install -m 0644 "$pkg.desktop" "$root/usr/share/APPLaunch/applications/$pkg.desktop"
install -m 0755 "$bin" "$root/usr/share/APPLaunch/bin/$pkg"
install -m 0644 icon.png "$root/usr/share/APPLaunch/share/images/$pkg.png"
install -m 0644 LICENSE "$root/usr/share/doc/$pkg/copyright"
install -m 0644 gh0st-app-NOTICES.txt "$root/usr/share/doc/$pkg/gh0st-app-NOTICES.txt"

dpkg-deb --root-owner-group --build "$root" "${pkg}_${ver}_${arch}.deb"
