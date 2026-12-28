#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
swift build -c release
app=dist/Tenfold.app/Contents
mkdir -p "$app/MacOS" "$app/Resources"
cp .build/release/Tenfold "$app/MacOS/Tenfold"
cp -R .build/release/Tenfold_Tenfold.bundle "$app/Resources/"
cat > "$app/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>org.barbalet.tenfold</string>
<key>CFBundleName</key><string>Tenfold</string>
<key>CFBundleExecutable</key><string>Tenfold</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>0.1</string>
<key>CFBundleVersion</key><string>1</string>
<key>LSMinimumSystemVersion</key><string>14.0</string>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
PLIST
codesign --force --sign - dist/Tenfold.app
