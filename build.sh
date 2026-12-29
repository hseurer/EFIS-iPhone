#!/bin/bash
# Builds an unsigned EFIS.ipa.  Needs a Mac with Xcode (GitHub Actions supplies one).
set -euo pipefail
cd "$(dirname "$0")"
rm -rf out && mkdir -p out/Payload/EFIS.app
APP=out/Payload/EFIS.app
SDK=$(xcrun --sdk iphoneos --show-sdk-path)
FLAGS=(-target arm64-apple-ios15.0 -isysroot "$SDK" -O2 -Wall -ICore)
for f in ahrs nav gfx map efis; do
    xcrun --sdk iphoneos clang "${FLAGS[@]}" -std=gnu11 -c "Core/$f.c" -o "out/$f.o"
done
xcrun --sdk iphoneos clang "${FLAGS[@]}" -fobjc-arc App/main.m out/*.o -o "$APP/EFIS" \
    -framework UIKit -framework Foundation -framework CoreMotion -framework CoreLocation \
    -framework QuartzCore -framework CoreGraphics
cp App/Info.plist Resources/* "$APP/"
plutil -lint "$APP/Info.plist"
plutil -insert DTPlatformName -string iphoneos "$APP/Info.plist"
plutil -insert DTSDKName -string "iphoneos$(xcrun --sdk iphoneos --show-sdk-version)" "$APP/Info.plist"
(cd out && zip -qr EFIS.ipa Payload)
ls -l out/EFIS.ipa
