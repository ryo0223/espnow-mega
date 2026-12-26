#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
SDK="${ANDROID_SDK_ROOT:-${ANDROID_HOME:-$HOME/.local/android-sdk}}"
BT_VERSION="${BUILD_TOOLS_VERSION:-35.0.0}"
PLATFORM_VERSION="${PLATFORM_VERSION:-35}"
BT="$SDK/build-tools/$BT_VERSION"
ANDROID_JAR="$SDK/platforms/android-$PLATFORM_VERSION/android.jar"

if [ ! -f "$ANDROID_JAR" ]; then
    echo "android.jar not found: $ANDROID_JAR" >&2
    exit 1
fi
for tool in "$BT/aapt2" "$BT/d8" "$BT/zipalign" "$BT/apksigner"; do
    if [ ! -x "$tool" ] && [ ! -f "$tool" ]; then
        echo "Build tool not found: $tool" >&2
        exit 1
    fi
done

JAVAC="${JAVAC:-$HOME/.local/jdk-21/bin/javac}"
if [ ! -x "$JAVAC" ]; then
    JAVAC="$(command -v javac || true)"
fi
if [ -z "$JAVAC" ] || [ ! -x "$JAVAC" ]; then
    echo "javac not found (set JAVAC=/path/to/javac)" >&2
    exit 1
fi

OUT="$ROOT/build"
rm -rf "$OUT"
mkdir -p "$OUT/gen" "$OUT/classes" "$OUT/dex" "$OUT/res"

"$BT/aapt2" compile --dir "$ROOT/res" -o "$OUT/res/resources.zip"
"$BT/aapt2" link \
    -o "$OUT/unsigned.apk" \
    -I "$ANDROID_JAR" \
    --manifest "$ROOT/AndroidManifest.xml" \
    -R "$OUT/res/resources.zip" \
    --auto-add-overlay \
    --java "$OUT/gen" \
    --min-sdk-version 26 \
    --target-sdk-version 35 \
    --version-code 1 \
    --version-name 0.1.0

mapfile -t SOURCES < <(find "$ROOT/src" "$OUT/gen" -name '*.java' -print | sort)
"$JAVAC" \
    -encoding UTF-8 \
    --release 8 \
    -Xlint:-options \
    -classpath "$ANDROID_JAR" \
    -d "$OUT/classes" \
    "${SOURCES[@]}"

mapfile -t CLASSES < <(find "$OUT/classes" -name '*.class' -print | sort)
"$BT/d8" --release --min-api 26 --lib "$ANDROID_JAR" --output "$OUT/dex" "${CLASSES[@]}"

(cd "$OUT/dex" && zip -q "$OUT/unsigned.apk" classes.dex)
"$BT/zipalign" -f -p 4 "$OUT/unsigned.apk" "$OUT/aligned.apk"

KEYSTORE="${DEBUG_KEYSTORE:-$HOME/.android/debug.keystore}"
if [ ! -f "$KEYSTORE" ]; then
    mkdir -p "$(dirname "$KEYSTORE")"
    "$HOME/.local/jdk-21/bin/keytool" -genkeypair \
        -keystore "$KEYSTORE" \
        -storepass android -keypass android \
        -alias androiddebugkey \
        -keyalg RSA -keysize 2048 -validity 10000 \
        -dname "CN=Android Debug,O=Android,C=US" >/dev/null 2>&1
fi
"$BT/apksigner" sign \
    --ks "$KEYSTORE" \
    --ks-key-alias androiddebugkey \
    --ks-pass pass:android \
    --key-pass pass:android \
    --out "$OUT/espnow-live-video.apk" \
    "$OUT/aligned.apk"
"$BT/apksigner" verify --verbose "$OUT/espnow-live-video.apk" >/dev/null

echo "APK: $OUT/espnow-live-video.apk"
ls -lh "$OUT/espnow-live-video.apk"
