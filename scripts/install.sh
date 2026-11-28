#!/usr/bin/env bash
# RoboStudio Prebuilt Single-Binary Installer (Linux x86_64 / macOS arm64)
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/JUANWANG-BUAA/robo-studio/main/scripts/install.sh | bash
set -euo pipefail

REPO="JUANWANG-BUAA/robo-studio"
INSTALL_DIR="${ROBOSTUDIO_INSTALL_DIR:-$HOME/.local/bin}"
VERSION="${ROBOSTUDIO_VERSION:-latest}"

OS="$(uname -s)"
ARCH="$(uname -m)"

case "${OS}:${ARCH}" in
  Linux:x86_64)  ASSET="robostudio-linux-x86_64" ;;
  Darwin:arm64)  ASSET="robostudio-macos-arm64" ;;
  *)
    echo "[robostudio] Prebuilt binary not published for ${OS}/${ARCH}."
    echo "[robostudio] Build from source in ~20s:"
    echo "  git clone https://github.com/${REPO}.git && cd robo-studio && ./scripts/start.sh --build"
    exit 1
    ;;
esac

if [[ "$VERSION" == "latest" ]]; then
  BASE_URL="https://github.com/${REPO}/releases/latest/download"
else
  BASE_URL="https://github.com/${REPO}/releases/download/${VERSION}"
fi

mkdir -p "$INSTALL_DIR"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "[robostudio] Downloading ${ASSET} (${VERSION})..."
curl -fsSL "${BASE_URL}/${ASSET}" -o "${TMP_DIR}/${ASSET}"
curl -fsSL "${BASE_URL}/${ASSET}.sha256" -o "${TMP_DIR}/${ASSET}.sha256"

echo "[robostudio] Verifying SHA256 checksum..."
(
  cd "$TMP_DIR"
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum -c "${ASSET}.sha256"
  else
    shasum -a 256 -c "${ASSET}.sha256"
  fi
)

install -m 0755 "${TMP_DIR}/${ASSET}" "${INSTALL_DIR}/robostudio"
echo ""
echo "[robostudio] Installed successfully to: ${INSTALL_DIR}/robostudio"
if ! echo ":${PATH}:" | grep -q ":${INSTALL_DIR}:"; then
  echo "[robostudio] Add to PATH: export PATH=\"${INSTALL_DIR}:\$PATH\""
fi
echo "[robostudio] Launch now:"
echo "  ${INSTALL_DIR}/robostudio serve --bind 127.0.0.1:9000 --source slam_demo"
