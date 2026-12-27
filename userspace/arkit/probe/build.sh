#!/bin/sh
# Build Probe.app for a visionOS device without an Xcode project; then ./puck.sh install userspace/arkit/probe/out/Probe.app
set -eu
cd "$(dirname "$0")"
rm -rf out; mkdir -p out/Probe.app
xcrun --sdk xros swiftc -target arm64-apple-xros26.0 -O -warnings-as-errors -parse-as-library -module-name Probe Probe.swift -o out/Probe.app/Probe
cat > out/Probe.app/Info.plist <<'PL'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>org.unixnu.puck.probe</string>
<key>CFBundleExecutable</key><string>Probe</string>
<key>CFBundleName</key><string>Probe</string>
<key>CFBundleDisplayName</key><string>Probe</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleVersion</key><string>1</string>
<key>CFBundleShortVersionString</key><string>1.0</string>
<key>CFBundleSupportedPlatforms</key><array><string>XROS</string></array>
<key>DTPlatformName</key><string>xros</string>
<key>NSHandsTrackingUsageDescription</key><string>Shows whether hands are tracked.</string>
<key>NSWorldSensingUsageDescription</key><string>Shows whether the head is tracked.</string>
<key>MinimumOSVersion</key><string>26.0</string>
<key>LSRequiresIPhoneOS</key><true/>
<key>UIDeviceFamily</key><array><integer>7</integer></array>
<key>UIRequiredDeviceCapabilities</key><array><string>arm64</string></array>
<key>UIApplicationSceneManifest</key><dict><key>UIApplicationSupportsMultipleScenes</key><true/><key>UISceneConfigurations</key><dict/></dict>
</dict></plist>
PL
echo "built out/Probe.app"
