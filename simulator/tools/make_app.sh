#!/bin/sh
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="$HERE/build"
APP="$BUILD/SO-101 Simulator.app"

if [ ! -x "$BUILD/simulator" ]; then
    echo "No simulator at $BUILD/simulator. Build it first:" >&2
    echo "  cmake -S simulator -B simulator/build && cmake --build simulator/build" >&2
    exit 1
fi

rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources/assets"
cp "$BUILD/simulator" "$APP/Contents/MacOS/simulator"
cp -R "$HERE/model" "$APP/Contents/Resources/model"
cp -R "$HERE/default_worlds" "$APP/Contents/Resources/default_worlds"
cp -R "$HERE/wrist_cameras" "$APP/Contents/Resources/wrist_cameras"
cp "$HERE/joint_map.txt" "$HERE/../streamer/reference_calibration.txt" "$APP/Contents/Resources/"
cp "$HERE/assets/font.pgm" "$APP/Contents/Resources/assets/font.pgm"
cp "$HERE/assets/small_empty_room_1_white_2k.hdr" "$HERE/assets/small_empty_room_1-LICENSE.txt" "$APP/Contents/Resources/assets/"
cp "$BUILD/normals.bin" "$APP/Contents/Resources/normals.bin" || true
cp "$HERE/assets/icon.icns" "$APP/Contents/Resources/icon.icns"

cat > "$APP/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key><string>SO-101 Simulator</string>
    <key>CFBundleDisplayName</key><string>SO-101 Simulator</string>
    <key>CFBundleIdentifier</key><string>com.so101.simulator</string>
    <key>CFBundleExecutable</key><string>simulator</string>
    <key>CFBundleIconFile</key><string>icon</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>1.0</string>
    <key>CFBundleVersion</key><string>1</string>
    <key>CFBundleInfoDictionaryVersion</key><string>6.0</string>
    <key>LSMinimumSystemVersion</key><string>11.0</string>
    <key>LSApplicationCategoryType</key><string>public.app-category.education</string>
    <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
PLIST

codesign --force --sign - "$APP" >/dev/null 2>&1 || echo "Could not sign the app; it may still run." >&2
echo "Made $APP"

if [ "$1" = "--install" ]; then
    TARGET="/Applications"
    [ -w "$TARGET" ] || TARGET="$HOME/Applications"
    mkdir -p "$TARGET"
    rm -rf "$TARGET/SO-101 Simulator.app"
    cp -R "$APP" "$TARGET/"
    echo "Put a copy in $TARGET"
fi
