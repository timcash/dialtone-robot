#!/bin/sh
# Download-only installer for dialtone-robot. No PATH changes or daemon startup.
main() {
    set -eu
    install_dir=${DIALTONE_ROBOT_INSTALL_DIR:-"$HOME/.local/bin"}
    release_base=${DIALTONE_ROBOT_RELEASE_BASE_URL:-"https://dialtone.earth/releases/dialtone-robot"}
    version=${DIALTONE_ROBOT_VERSION:-""}
    while [ "$#" -gt 0 ]; do
        case "$1" in
            --version) version=$2; shift 2 ;;
            --install-dir) install_dir=$2; shift 2 ;;
            -h|--help)
                printf 'usage: install.sh [--version vX.Y.Z] [--install-dir DIR]\n'
                exit 0 ;;
            *) printf 'unknown option: %s\n' "$1" >&2; exit 2 ;;
        esac
    done
    os=$(uname -s | tr '[:upper:]' '[:lower:]')
    arch=$(uname -m | sed 's/x86_64/amd64/;s/aarch64/arm64/')
    asset="dialtone-robot-${os}-${arch}"
    base="${release_base%/}/latest/download"
    if [ -n "$version" ]; then
        base="${release_base%/}/download/${version}"
    fi
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' 0
    curl -fsSL -A "dialtone-installer/1.0" "${base}/${asset}" -o "$tmp/${asset}"
    curl -fsSL -A "dialtone-installer/1.0" "${base}/${asset}.sha256" -o "$tmp/${asset}.sha256"
    (cd "$tmp" && (sha256sum -c "${asset}.sha256" 2>/dev/null || shasum -a 256 -c "${asset}.sha256"))
    mkdir -p "$install_dir"
    chmod +x "$tmp/${asset}"
    mv -f "$tmp/${asset}" "$install_dir/dialtone-robot"
    printf 'installed %s/dialtone-robot\n' "$install_dir"
}
main "$@"
