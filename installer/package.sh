#!/usr/bin/env bash
# Packs the GUI built by PyInstaller, the launcher and the SITL builds for this system:
#
#   installer/package.sh 1.0.42
#
#   Linux:  dist/ArduPilot-SITL-Linux-<arch>.deb and .tar.gz
#   macOS:  dist/ArduPilot-SITL-macOS-<arch>.dmg
#
# Before it (see .github/workflows/release.yml): sitl.sh <vehicle> --build --fetch-only for both vehicles, and
# PyInstaller. The installed program writes to the user's own data folder (see data_folder in sitl_gui.py).
set -euo pipefail
version="${1:?which version?}"
cd "$(dirname "${BASH_SOURCE[0]}")/.."
arch="$(uname -m)"
site=https://github.com/MohammadAdib/ardupilot-sitl

# What the program runs, beside it: $1 is the folder.
add_sitl() {
  local v
  mkdir -p "$1/autotest" "$1/assets"
  cp sitl.sh nolog.parm README.md LICENSE "$1/"
  cp autotest/locations.txt "$1/autotest/"
  cp assets/icon.png "$1/assets/"
  for v in copter plane; do
    mkdir -p "$1/$v"
    cp "$v/$v.parm" "$v/git.txt" "$v/COPYING.txt" "$v/ardu$v" "$1/$v/"
    chmod 755 "$1/$v/ardu$v"
  done
  chmod 755 "$1/sitl.sh"
}

if [[ "$(uname -s)" == Darwin ]]; then
  app="dist/ArduPilot SITL.app"
  add_sitl "$app/Contents/Resources"
  plist="$app/Contents/Info.plist"
  /usr/libexec/PlistBuddy -c "Set :CFBundleShortVersionString $version" "$plist"
  /usr/libexec/PlistBuddy -c "Add :CFBundleVersion string $version" "$plist" 2>/dev/null ||
    /usr/libexec/PlistBuddy -c "Set :CFBundleVersion $version" "$plist"
  # The oldest macOS it runs on: what the most demanding of its programs and libraries was made for.
  oldest="$(find "$app" -type f -print0 | xargs -0 file | grep Mach-O | sed 's/:[[:space:]].*//; s/ (for architecture.*//' | sort -u |
    while IFS= read -r f; do otool -l "$f" | awk '$1 == "minos" {print $2} $2 == "LC_VERSION_MIN_MACOSX" {v = 1} v && $1 == "version" {print $2; v = 0}'; done |
    sort -t. -k1,1n -k2,2n | tail -n 1)"
  echo "Runs on macOS $oldest or later"
  /usr/libexec/PlistBuddy -c "Add :LSMinimumSystemVersion string $oldest" "$plist" 2>/dev/null ||
    /usr/libexec/PlistBuddy -c "Set :LSMinimumSystemVersion $oldest" "$plist"
  # Not a developer's signature (that takes a paid Apple account), only a seal: Apple silicon runs nothing without one.
  for b in copter/arducopter plane/arduplane; do codesign --force --sign - "$app/Contents/Resources/$b"; done
  codesign --force --deep --sign - "$app"
  codesign --verify --deep --strict "$app"
  stage="$(mktemp -d)"
  cp -R "$app" "$stage/"
  ln -s /Applications "$stage/Applications"
  out="dist/ArduPilot-SITL-macOS-$arch.dmg"
  rm -f "$out"
  for try in 1 2 3 4 5; do        # hdiutil now and then finds its own disk "busy"
    hdiutil create -quiet -volname "ArduPilot SITL" -srcfolder "$stage" -format UDZO "$out" && break
    [[ $try -lt 5 ]] || exit 1
    sleep 5
  done
  rm -rf "$stage"
  ls -lh "$out"
  exit 0
fi

# Linux: PyInstaller's folder is the program's; its executable is called "ArduPilot SITL".
name=ardupilot-sitl
tree="$(mktemp -d)"
trap 'rm -rf "$tree"' EXIT
prog="$tree/deb/opt/$name"
mkdir -p "$prog"
cp -R "dist/ArduPilot SITL/." "$prog/"
mv "$prog/ArduPilot SITL" "$prog/$name"
add_sitl "$prog"

# any distribution: unpack it anywhere and run ardupilot-sitl in it
mkdir "$tree/tar"
cp -R "$prog" "$tree/tar/$name"
tar -C "$tree/tar" --owner=0 --group=0 -czf "dist/ArduPilot-SITL-Linux-$arch.tar.gz" "$name"

# Debian, Ubuntu and their kin
mkdir -p "$tree/deb/usr/bin" "$tree/deb/usr/share/applications" "$tree/deb/usr/share/icons/hicolor/256x256/apps" "$tree/deb/DEBIAN"
ln -s "/opt/$name/$name" "$tree/deb/usr/bin/$name"
python3 -c 'import sys; from PIL import Image; Image.open(sys.argv[1]).resize((256, 256), Image.LANCZOS).save(sys.argv[2])' \
  assets/icon.png "$tree/deb/usr/share/icons/hicolor/256x256/apps/$name.png"
cat > "$tree/deb/usr/share/applications/$name.desktop" <<DESKTOP
[Desktop Entry]
Type=Application
Name=ArduPilot SITL
Comment=Fly simulated ArduPilot copters and planes
Exec=/opt/$name/$name
Icon=$name
Terminal=false
Categories=Development;Science;
DESKTOP
glibc="$(getconf GNU_LIBC_VERSION | awk '{print $2}')"
cat > "$tree/deb/DEBIAN/control" <<CONTROL
Package: $name
Version: $version
Architecture: $(dpkg --print-architecture)
Maintainer: Mohammad Adib <MohammadAdib@users.noreply.github.com>
Installed-Size: $(du -sk "$tree/deb" | cut -f1)
Depends: bash, libc6 (>= $glibc), libstdc++6, libx11-6, libgl1, fontconfig
Section: science
Priority: optional
Homepage: $site
Description: GUI and SITL builds for simulated ArduPilot vehicles
 Starts simulated copters and planes, shows and commands them on a map, sets
 their wind, and streams the view from their nose as RTSP video.
CONTROL
dpkg-deb --root-owner-group -Zxz --build "$tree/deb" "dist/ArduPilot-SITL-Linux-$arch.deb"
ls -lh dist/ArduPilot-SITL-Linux-*
