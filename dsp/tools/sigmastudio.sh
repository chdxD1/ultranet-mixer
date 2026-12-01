#!/usr/bin/env bash
# Run SigmaStudio 4.7 under Wine (prefix ~/.wine-sigma, real .NET 4.8, Windows 7).
#
#   sigmastudio.sh install ~/Downloads/adi_sigmastudio-rel4.7-x64.exe
#   sigmastudio.sh                 # launch SigmaStudio on a virtual X display (:99, Xvfb)
#   sigmastudio.sh desktop         # launch it on your real desktop instead
#   sigmastudio.sh shot out.png    # screenshot the virtual display
#   sigmastudio.sh server          # start the TCPi -> USBi bridge (run in a second terminal)
#
# In SigmaStudio use a TCPIP block (127.0.0.1, port 8086) instead of USBi.
# The virtual display keeps SigmaStudio off the real screen; xdotool/import
# drive and capture it there (used by Claude to operate SigmaStudio).
set -euo pipefail
export WINEPREFIX="${WINEPREFIX:-$HOME/.wine-sigma}"
export WINEDEBUG="${WINEDEBUG:--all}"
here="$(cd "$(dirname "$0")" && pwd)"
driver="${M1DRV_TOOLS:-$HOME/src/m1-drv-public/tools}"

XVFB_DISPLAY="${XVFB_DISPLAY:-:99}"

ensure_xvfb() {
    if ! xdpyinfo -display "$XVFB_DISPLAY" >/dev/null 2>&1; then
        Xvfb "$XVFB_DISPLAY" -screen 0 1920x1080x24 -nolisten tcp >/dev/null 2>&1 &
        sleep 2
    fi
}

find_exe() {
    find "$WINEPREFIX/drive_c" -iname 'SStudio.exe' 2>/dev/null | head -1
}

case "${1:-run}" in
    install)
        [ -f "${2:-}" ] || { echo "usage: $0 install <adi_sigmastudio-rel4.7-x64.exe>"; exit 1; }
        wine "$2"
        echo "installed: $(find_exe)"
        ;;
    server)
        shift
        exec python3 "$here/tcpi_server.py" --driver "$driver" "$@"
        ;;
    run)
        exe="$(find_exe)"
        [ -n "$exe" ] || { echo "SigmaStudio not installed in $WINEPREFIX; run: $0 install <installer.exe>"; exit 1; }
        ensure_xvfb
        unset WAYLAND_DISPLAY
        export DISPLAY="$XVFB_DISPLAY"
        # Wine's own desktop window gives the app a window manager on the bare Xvfb
        exec wine explorer /desktop=sigma,1920x1080 "$exe"
        ;;
    desktop)
        exe="$(find_exe)"
        [ -n "$exe" ] || { echo "SigmaStudio not installed in $WINEPREFIX"; exit 1; }
        exec wine "$exe"
        ;;
    shot)
        exec import -display "$XVFB_DISPLAY" -window root "${2:-shot.png}"
        ;;
    *)
        echo "usage: $0 [install <exe> | server [args] | run | desktop | shot <png>]"; exit 1 ;;
esac
