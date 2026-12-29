#!/bin/sh

# release text, tag as argument

set -e

VERSION=$(grep -oE '[0-9]+\.[0-9]+\.[0-9]+' src/Version.h)
TAG=${1:-v$VERSION}

if [ "$TAG" != "v$VERSION" ]; then
    echo "tag $TAG, but src/Version.h says $VERSION" >&2
    exit 1
fi

FILES="https://github.com/admtrv/BulletEngine/releases/download/$TAG/BulletEngine-$VERSION"

cat <<TEXT
<p align="center">
    <img src="https://raw.githubusercontent.com/admtrv/BulletEngine/$TAG/docs/images/BulletEngine.png" alt="BulletEngine Logo" width="350">
</p>

BulletEngine \`$VERSION\` is a small but complete cross-platform 3D/2D game engine in C++ with Lua scripting, ECS architecture and its own editor.

## Downloads

| | Linux x86_64 | macOS arm64 | Windows x86_64 |
|---|---|---|---|
| **Editor** | [download]($FILES-Linux-x86_64.tar.gz) | [download]($FILES-macOS-arm64.tar.gz) | [download]($FILES-Windows-x86_64.zip) |
| **Template Release** | [download]($FILES-Template-Linux-x86_64-Release.tar.gz) | [download]($FILES-Template-macOS-arm64-Release.tar.gz) | [download]($FILES-Template-Windows-x86_64-Release.zip) |
| **Template Debug** | [download]($FILES-Template-Linux-x86_64-Debug.tar.gz) | [download]($FILES-Template-macOS-arm64-Debug.tar.gz) | [download]($FILES-Template-Windows-x86_64-Debug.zip) |
| **Requires** | Ubuntu 24.04 or newer | macOS 15 or newer | Windows 10 or newer |

## Templates

Template is a prebuilt game executable, editor turns it into your game. Editor comes with templates of its own platform. For other platforms unpack theirs next to editor, archives already carry right folders:

\`\`\`
BulletEngine/
├── BulletEngine
└── templates/
    ├── Linux-x86_64/
    │   ├── Release/
    │   └── Debug/
    ├── macOS-arm64/
    │   ├── Release/
    │   └── Debug/
    └── Windows-x86_64/
        ├── Release/
        └── Debug/
\`\`\`

1. Open project in editor
2. Open \`Project > Build\`, pick platform and configuration
3. Press \`Build\`

Game appears in project folder, under \`Build/<platform>/<configuration>\`. Every platform builds from any editor, macOS app is signed only when built on macOS. Linux and macOS games built on Windows need \`chmod +x\` on game executable.
TEXT

# nothing to compare first release with
PREVIOUS=$(git describe --tags --abbrev=0 --match 'v*' "HEAD^" 2>/dev/null || true)

if [ -n "$PREVIOUS" ]; then
    printf '\n## Changes\n\n'
    git log "$PREVIOUS..HEAD" --no-merges --format='- %s'
fi
