#!/bin/sh
cd "$(dirname "$0")"

dirbase="$(basename "$(pwd)")"

if [ -n "$GRAVITON_VERSION_TAG" ]; then
    version="$GRAVITON_VERSION_TAG"
elif [ -e ".git" ]; then
    version="$(git describe --tags --always --dirty)"
elif [ "$(echo "${dirbase}" | cut -c1-9)" = "graviton-" ]; then
    version=$(echo "${dirbase}" | cut -c10-)
    version="v${version##v}"
elif [ "$(echo "${dirbase}" | cut -c1-19)" = "gravity-bootloader-" ]; then
    version=$(echo "${dirbase}" | cut -c20-)
    version="v${version##v}"
else
    version="unknown"
fi

echo "#define BUILD_TAG \"$version\""
