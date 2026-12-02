#!/usr/bin/env bash
# Fail-fast on any error and resolve to the repo root regardless of where
# the script is invoked from.
set -e
cd "$(dirname "$0")/.."

FORMAT="pyinstaller"
USE_DOCKER=false
REBUILD_DOCKER=false
CLEAN_DOCKER=false
CLEAN_PYINSTALLER=false

while [[ $# -gt 0 ]]; do
    case "$1" in
        --deb)               FORMAT="deb" ;;
        --installer)         FORMAT="installer" ;;
        --pyinstaller)       FORMAT="pyinstaller" ;;
        --docker)            USE_DOCKER=true ;;
        --rebuild-docker)    USE_DOCKER=true; REBUILD_DOCKER=true ;;
        --clean-docker)      USE_DOCKER=true; REBUILD_DOCKER=true; CLEAN_DOCKER=true ;;
        --clean-pyinstaller) CLEAN_PYINSTALLER=true ;;
        *) echo "Unknown option: $1" >&2; exit 1 ;;
    esac
    shift
done

# Linux builds must be based on Ubuntu 20.04, whatever this machine runs: the
# bundle carries the build system's libraries and glibc floor. Anywhere else the
# build goes to the 20.04 builder image, and without Docker it stops. CI and
# --docker run this script again inside that image, where the check passes.
is_ubuntu_2004() {
    ( . "${1:-/etc/os-release}" && [ "${ID:-}" = ubuntu ] && [ "${VERSION_ID:-}" = "20.04" ] ) 2>/dev/null
}
os_name() {
    ( . /etc/os-release && echo "${PRETTY_NAME:-$ID}" ) 2>/dev/null || echo unknown
}
need_docker() {
    echo "ERROR: Linux builds must run on Ubuntu 20.04 and this machine is $(os_name), but $1." >&2
    echo "       Fix Docker (or podman, CONTAINER=podman) so the build can use the 20.04 builder image, or run this on Ubuntu 20.04." >&2
    exit 1
}
if ! is_ubuntu_2004 && [ "$USE_DOCKER" = false ]; then
    echo "This machine is $(os_name), not Ubuntu 20.04: building in the 20.04 builder image."
    USE_DOCKER=true
fi

# --docker: re-invoke this script inside a pinned Ubuntu 20.04 container for
# reproducible glibc/GTK linkage. Ensures the binary runs on Ubuntu >= 20.04
# regardless of the dev machine's OS.
#
# The builder image (burt/puck-deb-u20, shared with the other app; override with
# BUILDER_IMAGE) holds the system libs, CPython 3.12 and the prebuilt wxPython
# wheel. This repo's requirements.txt is installed into it on every run, so
# --rebuild-docker is only needed after a Python/wxPython or Dockerfile change.
#
# CONTAINER=docker|podman picks the runtime (default docker when installed, else
# podman). Rootless podman maps the container's --user to a sub-uid unless
# --userns=keep-id, so the build output would not be the caller's.
if [ "$USE_DOCKER" = true ]; then
    if [ -z "${CONTAINER:-}" ]; then
        command -v docker >/dev/null 2>&1 && CONTAINER=docker || CONTAINER=podman
    fi
    command -v "$CONTAINER" >/dev/null 2>&1 || need_docker "$CONTAINER is not installed"
    "$CONTAINER" info >/dev/null 2>&1 || need_docker "$CONTAINER cannot be reached"
    USERNS=()
    case "$("$CONTAINER" --version 2>/dev/null)" in  # podman, or podman-docker's docker
        *[Pp]odman*) USERNS=(--userns=keep-id) ;;
    esac

    IMAGE="${BUILDER_IMAGE:-burt/puck-deb-u20:latest}"

    if [ "$REBUILD_DOCKER" = true ] || ! "$CONTAINER" image inspect "$IMAGE" >/dev/null 2>&1; then
        echo "Building Docker builder image..."
        DOCKER_BUILD_FLAGS=()
        [ "$CLEAN_DOCKER" = true ] && DOCKER_BUILD_FLAGS+=(--no-cache)
        "$CONTAINER" build "${DOCKER_BUILD_FLAGS[@]}" -t "$IMAGE" -f scripts/Dockerfile.builder .
    fi

    CLEAN_ARG=""
    [ "$CLEAN_PYINSTALLER" = true ] && CLEAN_ARG=" --clean-pyinstaller"

    # FIRMWARE_DIR (optional) may be anywhere on the host: mount it read-only.
    FW_ARGS=()
    if [ -n "${FIRMWARE_DIR:-}" ]; then
        [ -d "$FIRMWARE_DIR" ] || { echo "ERROR: FIRMWARE_DIR '$FIRMWARE_DIR' not found." >&2; exit 1; }
        FW_ARGS=(-v "$(cd "$FIRMWARE_DIR" && pwd):/firmware:ro" -e FIRMWARE_DIR=/firmware)
    fi
    "$CONTAINER" run --rm "${USERNS[@]}" \
        --user "$(id -u):$(id -g)" \
        -v "$(pwd):/build" \
        "${FW_ARGS[@]}" \
        -w /build \
        "$IMAGE" \
        bash -c "uv pip install -q --python /opt/puckbuild -r requirements.txt && VENV_ROOT=/opt/puckbuild bash scripts/build-linux-installer.sh --${FORMAT}${CLEAN_ARG}"
    exit 0
fi

# The app ships an empty firmware/ folder for the technician's .ebin files.
# FIRMWARE_DIR (optional) pre-fills it; check it before the (slow) PyInstaller
# run rather than failing at the copy after it.
if [ -n "${FIRMWARE_DIR:-}" ] && [ ! -d "$FIRMWARE_DIR" ]; then
    echo "ERROR: FIRMWARE_DIR '$FIRMWARE_DIR' not found." >&2
    exit 1
fi
# firmware/ under $1 with a README.txt saying where to get the firmware,
# filled from FIRMWARE_DIR when set, writable by every user (the deb keeps the
# mode: dpkg-deb --root-owner-group only changes owners).
ship_firmware_dir() {
    mkdir -p "$1/firmware"
    [ -z "${FIRMWARE_DIR:-}" ] || cp -r "${FIRMWARE_DIR}/." "$1/firmware/"
    echo 'Get the latest firmware from https://barrett.com/puck-firmware' > "$1/firmware/README.txt"
    chmod 0777 "$1/firmware"
}

# VENV_ROOT is overridden to /opt/puckbuild when invoked from --docker above.
# Defaults to the repo-root .venv created by scripts/setup-venv.sh.
VENV_ROOT="${VENV_ROOT:-.venv}"

if [ -x "${VENV_ROOT}/bin/python" ]; then
    PY="${VENV_ROOT}/bin/python"
elif [ -x "Scripts/python.exe" ]; then
    PY="Scripts/python.exe"
else
    echo "WARNING: no venv python found; falling back to system pyinstaller" >&2
    PY=""
fi

VERSION=v$(grep -m1 '^__version__' puckutility/version.py | grep -oE '[0-9]+\.[0-9]+\.[0-9]+')
TITLE_LINE=$(grep -m1 'SetTitle' puckutility/gui/app.py)
if echo "$TITLE_LINE" | grep -qiE '\bDEV\b'; then
    VERSION="${VERSION}-dev"
fi

# Resolve canopen source path — handles python3.X version variations and
# external venv roots set by --docker.
CANOPEN_SRC=$(ls -d "${VENV_ROOT}/lib/python3"*/site-packages/canopen/ 2>/dev/null | head -1)
if [ -z "$CANOPEN_SRC" ]; then
    echo "ERROR: canopen package not found in venv at ${VENV_ROOT}" >&2
    exit 1
fi

# Build PyInstaller binary into a staging directory common to both formats.
BINARY_STAGE="build/lin/.pyinstaller-stage"
rm -rf "${BINARY_STAGE}"
mkdir -p "${BINARY_STAGE}"

PYINSTALLER_ARGS=(
    puckutilityapp.py
    --name PuckUtilityApp
    --onedir
    --distpath "${BINARY_STAGE}"
    --add-data="${CANOPEN_SRC}:canopen/"
    --hiddenimport canopen
    --hiddenimport canopen.network
    --hiddenimport canopen.objectdictionary
    --hiddenimport canopen.node
    --hiddenimport canopen.node.base
    --hiddenimport canopen.node.local
    --hiddenimport canopen.node.remote
    --hiddenimport canopen.sdo
    --hiddenimport canopen.pdo
    --hiddenimport canopen.nmt
    --hiddenimport canopen.emcy
    --hiddenimport canopen.sync
    --hiddenimport canopen.variable
    --hiddenimport can
    --hiddenimport can.interfaces
    --hiddenimport can.interfaces.socketcan
    --hiddenimport can.interfaces.socketcan.socketcan
    --hiddenimport can.util
    --hiddenimport can.bit_timing
    --hiddenimport can.typechecking
    --hiddenimport p4core.can_backend
    --hiddenimport puckutility.gui.app
    --hiddenimport puckutility.controllers.canable
    --runtime-hook=scripts/set_x11.py
)

# wxWidgets hard-links a few system libs (libsecret, libnotify) that PyInstaller
# does not bundle. On a newer target they load from /usr/lib and reference GLib
# symbols our bundled (Ubuntu 20.04) GLib lacks (g_task_set_static_name,
# g_once_init_leave_pointer) -> crash at `import wx`. Bundle the build-env copies
# so they resolve from the bundle and match the bundled GLib. The build image
# must have them installed -- see Dockerfile.builder.
if [ "$(uname)" = "Linux" ]; then
    for soname in libsecret-1.so.0 libnotify.so.4; do
        src=$(find /usr/lib /lib -name "$soname" 2>/dev/null | head -1)
        if [ -n "$src" ]; then
            PYINSTALLER_ARGS+=(--add-binary="${src}:.")
            echo "Bundling ${soname} from ${src}"
        else
            echo "WARNING: ${soname} not found in build env; GUI may crash on newer targets" >&2
        fi
    done
fi

# Bundle GTK pixbuf loaders so PNG/JPEG rendering works on any Ubuntu version.
# gdk-pixbuf-query-loaders generates a cache with absolute paths; we replace
# them with a placeholder that the runtime hook swaps for sys._MEIPASS at
# launch time. This avoids depending on the target system's loader paths.
if [ "$(uname)" = "Linux" ]; then
    # Locate the gdk-pixbuf loaders DIRECTORY. Newer gdk-pixbuf (>= ~2.42) compiles the
    # PNG loader INTO libgdk-pixbuf, so libpixbufloader-png.so may not exist as a
    # separate file -- search for the loaders dir directly rather than via that file.
    # (The old "find ... libpixbufloader-png.so | xargs dirname" aborted the WHOLE build
    # under `set -e`: when the file was absent, empty input made `xargs` run `dirname`
    # with no argument -> exit 123 -> build died right here, before PyInstaller.)
    # The build machine's own multiarch dir first: on a host with i386
    # multiarch, /usr/lib/i386-linux-gnu sorts first and its 32-bit loaders
    # (and query tool) cannot load into the 64-bit app. find lists matches in
    # start-path order, so head -1 takes the native one when it exists.
    PIXBUF_LIBS=("/usr/lib/$(uname -m)-linux-gnu" /usr/lib64 /usr/lib)
    LOADERS_DIR=$(find "${PIXBUF_LIBS[@]}" -path '*/gdk-pixbuf-2.0/*/loaders' -type d 2>/dev/null | head -1)
    if [ -z "$LOADERS_DIR" ]; then
        _loader=$(find "${PIXBUF_LIBS[@]}" -name 'libpixbufloader-*.so' 2>/dev/null | head -1)
        [ -n "$_loader" ] && LOADERS_DIR=$(dirname "$_loader")
    fi
    GDK_QUERY=$(command -v gdk-pixbuf-query-loaders 2>/dev/null || \
        find "${PIXBUF_LIBS[@]}" -name 'gdk-pixbuf-query-loaders' 2>/dev/null | head -1)
    if [ -n "$LOADERS_DIR" ] && [ -n "$GDK_QUERY" ]; then
        CACHE_TEMPLATE="build/lin/pixbuf-loaders.cache"
        mkdir -p "$(dirname "$CACHE_TEMPLATE")"
        GDK_PIXBUF_MODULEDIR="${LOADERS_DIR}" "$GDK_QUERY" 2>/dev/null \
            | sed "s|${LOADERS_DIR}|MEIPASS_PLACEHOLDER/gdk-pixbuf-loaders|g" \
            > "${CACHE_TEMPLATE}"
        PYINSTALLER_ARGS+=(
            --add-data="${LOADERS_DIR}:gdk-pixbuf-loaders/"
            --add-data="${CACHE_TEMPLATE}:."
        )
        echo "Bundling pixbuf loaders from ${LOADERS_DIR}"
    else
        echo "WARNING: gdk-pixbuf loaders not found — PNG/JPEG may fail on target" >&2
    fi
fi

if [ "$CLEAN_PYINSTALLER" = true ]; then
    PYINSTALLER_ARGS=(--clean "${PYINSTALLER_ARGS[@]}")
fi

if [ -n "$PY" ]; then
    "$PY" -m PyInstaller "${PYINSTALLER_ARGS[@]}"
else
    pyinstaller "${PYINSTALLER_ARGS[@]}"
fi

# Barrett's licence and the third-party notices go beside the binary, so every
# format below carries them. p4core.licensing lists what PyInstaller bundled
# and stops the build on a component nobody reviewed or a licence the apps may
# not ship (p4core/licensing/reviewed.toml).
"${PY:-python3}" -m p4core.licensing --workpath build/PuckUtilityApp \
    --app "Puck Utility ${VERSION#v}" \
    --out "${BINARY_STAGE}/PuckUtilityApp/THIRD-PARTY-NOTICES.txt"
cp LICENSE "${BINARY_STAGE}/PuckUtilityApp/"

# ---------------------------------------------------------------------------
if [ "$FORMAT" = "pyinstaller" ]; then
# ---------------------------------------------------------------------------

    OUTDIR="build/lin/PuckUtilityApp-lin-${VERSION}"

    if [ -d "${OUTDIR}" ]; then
        find "${OUTDIR}" -mindepth 1 -delete
    fi
    rm -f "build/PuckUtilityApp-lin-${VERSION}.zip"

    cp -r "${BINARY_STAGE}/PuckUtilityApp/." "${OUTDIR}/"
    # Package data where p4core.paths.resource() looks beside the binary.
    mkdir -p "${OUTDIR}/puckutility" "${OUTDIR}/p4core"
    cp -r puckutility/data "${OUTDIR}/puckutility/"
    cp -r p4core/data      "${OUTDIR}/p4core/"
    cp -r config/          "${OUTDIR}/"
    cp system-config.ini   "${OUTDIR}/"
    cp scripts/reset_can.sh        "${OUTDIR}/"
    cp scripts/60-can.rules        "${OUTDIR}/"
    cp scripts/61-can-up.rules     "${OUTDIR}/"
    cp scripts/setup-socketcan.sh  "${OUTDIR}/"
    cp scripts/install-ubuntu.sh   "${OUTDIR}/"
    cp PuckUtilityApp.desktop      "${OUTDIR}/"
    cp PuckUtilityAppGuide.pdf     "${OUTDIR}/"
    ship_firmware_dir "${OUTDIR}"

    cd build/lin
    zip -r "../PuckUtilityApp-lin-${VERSION}.zip" "PuckUtilityApp-lin-${VERSION}"
    echo "Built: build/PuckUtilityApp-lin-${VERSION}.zip"

# ---------------------------------------------------------------------------
# deb: the app package plus the CAN adapter support packages (build-can-debs.sh)
# installer: the same packages wrapped in a self-extracting .run that asks which
#            CAN adapters to set up (scripts/linux-installer/)
elif [ "$FORMAT" = "deb" ] || [ "$FORMAT" = "installer" ]; then
# ---------------------------------------------------------------------------

    # dpkg version strings may not start with 'v'
    DEB_VERSION="${VERSION#v}"
    PKG_NAME="puckutilityapp"
    DEB_ROOT="build/deb/${PKG_NAME}_${DEB_VERSION}_amd64"

    rm -rf "${DEB_ROOT}"

    APP_DIR="${DEB_ROOT}/usr/share/puckutilityapp"
    mkdir -p "${APP_DIR}"
    mkdir -p "${DEB_ROOT}/usr/bin"
    mkdir -p "${DEB_ROOT}/usr/share/applications"
    mkdir -p "${DEB_ROOT}/usr/share/icons/hicolor/48x48/apps"
    mkdir -p "${DEB_ROOT}/usr/share/metainfo"
    mkdir -p "${DEB_ROOT}/usr/share/pixmaps"
    mkdir -p "${DEB_ROOT}/DEBIAN"

    # --- App binary and data files ------------------------------------------
    cp -r "${BINARY_STAGE}/PuckUtilityApp/." "${APP_DIR}/"
    chmod 755 "${APP_DIR}/PuckUtilityApp"
    mkdir -p "${APP_DIR}/puckutility" "${APP_DIR}/p4core"
    cp -r puckutility/data "${APP_DIR}/puckutility/"
    cp -r p4core/data      "${APP_DIR}/p4core/"
    cp -r config/        "${APP_DIR}/"
    cp system-config.ini "${APP_DIR}/"
    cp scripts/reset_can.sh "${APP_DIR}/"
    ship_firmware_dir "${APP_DIR}"

    # Debian's place for a package's licence: /usr/share/doc/<package>/copyright
    mkdir -p "${DEB_ROOT}/usr/share/doc/${PKG_NAME}"
    cp LICENSE "${DEB_ROOT}/usr/share/doc/${PKG_NAME}/copyright"
    ln -s ../../puckutilityapp/THIRD-PARTY-NOTICES.txt \
        "${DEB_ROOT}/usr/share/doc/${PKG_NAME}/THIRD-PARTY-NOTICES.txt"

    # reset_can.sh at /usr/bin so the old udev rule path and manual invocation
    # both work (script uses sudo internally for manual use).
    cp scripts/reset_can.sh "${DEB_ROOT}/usr/bin/reset_can.sh"
    chmod 755 "${DEB_ROOT}/usr/bin/reset_can.sh"

    # Wrapper launched by both the desktop entry and the terminal.
    # tee writes to both the terminal (stdout) and a per-user log file.
    # The display environment (GDK_BACKEND=x11, GSETTINGS_BACKEND=memory,
    # GTK_IM_MODULE, NO_AT_BRIDGE) is set by the app ITSELF at startup -- see the
    # top of puckutility/gui/app.py -- so it applies identically whether launched from
    # the dock, the terminal, or `./puckutilityapp.py` in dev. Nothing to export
    # here (and exporting GDK_BACKEND=wayland here would override the app's x11
    # default and re-break the layout on Wayland).
    cat > "${DEB_ROOT}/usr/bin/PuckUtilityApp" << 'WRAPPER'
#!/bin/bash
# Display env (GDK_BACKEND=x11, GSETTINGS_BACKEND=memory, GTK_IM_MODULE,
# NO_AT_BRIDGE) is set by the app at startup -- see the top of puckutility/gui/app.py.
# Keep this wrapper minimal so dev and packaged runs behave identically.
cd /usr/share/puckutilityapp
# Skip system GIO modules: the bundled (old) GLib cannot load the newer system
# gio modules (gvfs/dconf/proxy/gnutls) and prints noisy "Failed to load module"
# warnings. The app does not use them (GSETTINGS_BACKEND=memory). Empty dir = load none.
export GIO_MODULE_DIR="/tmp/puck-empty-gio-$(id -un)"
mkdir -p "$GIO_MODULE_DIR" 2>/dev/null
LOG="/tmp/puckutilityapp-$(id -un).log"
echo "=== launch $(date --iso-8601=seconds) ===" >> "$LOG"
# pipefail: the wrapper exits with the app's status, not tee's, so a failed
# CLI run (calibrate, flash) is not reported as success.
set -o pipefail
/usr/share/puckutilityapp/PuckUtilityApp "$@" 2>&1 | tee -a "$LOG"
WRAPPER
    chmod 755 "${DEB_ROOT}/usr/bin/PuckUtilityApp"

    # --- Desktop integration ------------------------------------------------
    cat > "${DEB_ROOT}/usr/share/applications/PuckUtilityApp.desktop" << 'DESKTOP'
[Desktop Entry]
Type=Application
Terminal=false
Name=Puck Utility
Exec=/usr/bin/PuckUtilityApp
Icon=PuckUtilityApp
Categories=Utility;
StartupNotify=true
StartupWMClass=PuckUtilityApp
DESKTOP

    # Install the icon into the hicolor theme at multiple sizes. GNOME Software /
    # App Center won't render an app icon below 64x64 and uses 128x128 for the
    # listing header, so a lone 48x48 shows the generic placeholder. The source
    # BarrettIcon.png is only 48px, so the larger sizes are upscaled here —
    # drop in a crisp 256x256 (or SVG) master for sharp results. pixmaps/ is the
    # legacy fallback path.
    HICOLOR="${DEB_ROOT}/usr/share/icons/hicolor"
    if ! "${PY:-python3}" - puckutility/data/images/BarrettIcon.png "$HICOLOR" PuckUtilityApp <<'PYICON'
import os, sys
from PIL import Image
src, hicolor, name = sys.argv[1], sys.argv[2], sys.argv[3]
im = Image.open(src).convert("RGBA")
for sz in (48, 64, 128, 256):
    d = os.path.join(hicolor, f"{sz}x{sz}", "apps")
    os.makedirs(d, exist_ok=True)
    im.resize((sz, sz), Image.LANCZOS).save(os.path.join(d, f"{name}.png"))
PYICON
    then
        echo "WARNING: Pillow unavailable; installing single 48x48 icon only" >&2
        mkdir -p "${HICOLOR}/48x48/apps"
        cp puckutility/data/images/BarrettIcon.png "${HICOLOR}/48x48/apps/PuckUtilityApp.png"
    fi
    cp puckutility/data/images/BarrettIcon.png "${DEB_ROOT}/usr/share/pixmaps/PuckUtilityApp.png"

    # --- AppStream metadata -------------------------------------------------
    # Required for Ubuntu Software to show the icon, description, and version.
    RELEASE_DATE=$(date +%Y-%m-%d)
    cat > "${DEB_ROOT}/usr/share/metainfo/com.barrett.PuckUtilityApp.metainfo.xml" << METAINFO
<?xml version="1.0" encoding="UTF-8"?>
<component type="desktop-application">
  <id>com.barrett.PuckUtilityApp</id>
  <!-- metadata_license is MANDATORY: without it the whole component fails
       AppStream validation and GNOME Software/App Center silently drops it,
       leaving "Unknown publisher" / "License unknown" / no icon. -->
  <metadata_license>CC0-1.0</metadata_license>
  <project_license>BSD-2-Clause</project_license>
  <name>Puck Utility</name>
  <summary>Configure and calibrate Barrett Technology Puck motors</summary>
  <description>
    <p>
      Puck Utility is a desktop tool for configuring and calibrating Barrett
      Technology P4 series motor controllers (Pucks) over a CAN bus.
    </p>
    <p>
      It supports firmware flashing, CANopen object dictionary configuration,
      encoder and current-sense calibration, and CAN adapter setup.
    </p>
  </description>
  <icon type="stock">PuckUtilityApp</icon>
  <categories>
    <category>Utility</category>
  </categories>
  <url type="homepage">https://barrett.com</url>
  <!-- developer: new AppStream 1.0 form (Ubuntu 24.04+/26.04 App Center reads
       this for the publisher). developer_name is the deprecated form, kept for
       older AppStream on Ubuntu 20.04. -->
  <developer id="com.barrett">
    <name>Barrett Technology</name>
  </developer>
  <developer_name>Barrett Technology</developer_name>
  <launchable type="desktop-id">PuckUtilityApp.desktop</launchable>
  <!-- Links this component to the dpkg package so AppStream/App Center
       associate the package's install with this app's icon and publisher. -->
  <pkgname>${PKG_NAME}</pkgname>
  <releases>
    <release version="${DEB_VERSION}" date="${RELEASE_DATE}"/>
  </releases>
  <content_rating type="oars-1.1"/>
</component>
METAINFO

    # udev rules, the can-up service and the NetworkManager exclusion are NOT
    # in this package: they are the optional puck-can-* packages built below,
    # which the installer offers per adapter.

    # --- DEBIAN/control -----------------------------------------------------
    INSTALLED_SIZE=$(du -sk "${DEB_ROOT}" | cut -f1)
    cat > "${DEB_ROOT}/DEBIAN/control" << CONTROL
Package: ${PKG_NAME}
Version: ${DEB_VERSION}
Architecture: amd64
Section: utils
Priority: optional
Installed-Size: ${INSTALLED_SIZE}
Maintainer: Barrett Technology <bn@barrett.com>
Homepage: https://barrett.com
Depends: libgtk-3-0 | libgtk-3-0t64, libsdl2-2.0-0 | libsdl2-2.0-0t64, libnotify4 | libnotify4t64, libsm6 | libsm6t64, libxxf86vm1 | libxxf86vm1t64, libpcre2-32-0 | libpcre2-32-0t64, libsecret-1-0 | libsecret-1-0t64
Suggests: puck-can-peak, puck-can-canable
Replaces: pucktunerapp, p4checkoutapp
Description: Barrett Technology Puck Utility
 GUI utility for configuring and calibrating Barrett Technology P4 series Puck
 motor controllers over CAN bus. Supports firmware flashing, CANopen object
 dictionary configuration, encoder calibration, and CAN adapter setup.
CONTROL

    # --- DEBIAN/postinst ----------------------------------------------------
    # Desktop/icon/AppStream caches and per-user shortcuts. The CAN setup is in
    # the puck-can-* packages' own maintainer scripts.
    cat > "${DEB_ROOT}/DEBIAN/postinst" << 'POSTINST'
#!/bin/bash
set -e

# A puckutility deb from before the puck-can-* packages deletes this file when
# it is upgraded, which can be after puck-can-common wrote it.
if dpkg-query -W -f='${Status}' puck-can-common 2>/dev/null | grep -q 'ok installed'; then
    mkdir -p /etc/NetworkManager/conf.d
    printf '[keyfile]\nunmanaged-devices=type:can\n' > /etc/NetworkManager/conf.d/99-puck-can.conf
fi

# Best-effort refreshes (they fail harmlessly in a chroot / container).
if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database -q /usr/share/applications || true
fi

if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -f -t /usr/share/icons/hicolor || true
fi

if command -v appstreamcli >/dev/null 2>&1; then
    appstreamcli refresh --force || true
fi

# --- Per-user desktop integration ---------------------------------------
# apt and PackageKit (GNOME Software) run maintainer scripts with a sanitized
# environment, so SUDO_USER is NOT available here: under the documented
# `apt install ./foo.deb` path it is empty and ${SUDO_USER:-$USER} resolves to
# "root", which silently skipped BOTH the Desktop shortcut (no /root/Desktop)
# and the dock pin (gated on != root). Detect every live graphical session
# directly via its D-Bus socket at /run/user/<uid>/bus and integrate for each
# real (uid >= 1000) user instead of trusting SUDO_USER.
integrate_for_user() {
    _uid="$1"
    _bus="/run/user/${_uid}/bus"
    [ -S "$_bus" ] || return 0
    _user=$(getent passwd "$_uid" | cut -d: -f1)
    _home=$(getent passwd "$_uid" | cut -d: -f6)
    [ -n "$_user" ] && [ -n "$_home" ] || return 0

    # Everything in the user's home runs AS the user, via runuser: the home
    # is theirs, and root's cp/chmod/chown there would follow a symlink they
    # planted at the shortcut's path to any file on the system.
    # XDG_RUNTIME_DIR is passed alongside the bus address so gio/gsettings
    # resolve the user's session.
    _runas="runuser -u ${_user} -- env DBUS_SESSION_BUS_ADDRESS=unix:path=${_bus} XDG_RUNTIME_DIR=/run/user/${_uid}"

    # Deploy a trusted Desktop shortcut.
    if [ -d "${_home}/Desktop" ]; then
        _df="${_home}/Desktop/PuckUtilityApp.desktop"
        $_runas install -m 755 /usr/share/applications/PuckUtilityApp.desktop "$_df" || return 0
        # Ubuntu 22+ Nautilus needs the executable bit (above) AND the
        # metadata::trusted xattr. Set it directly; fall back to gio over the
        # session bus on older GVFS-only systems.
        $_runas python3 -c "
import os, sys
try:
    os.setxattr(sys.argv[1], 'user.metadata::trusted', b'true')
except Exception as e:
    print('Warning: xattr trust failed:', e, file=sys.stderr)
    sys.exit(1)
" "$_df" 2>/dev/null || \
            $_runas gio set "$_df" metadata::trusted true 2>/dev/null || true
    fi

    # Pin to the GNOME / Ubuntu dock (org.gnome.shell favorite-apps). Ubuntu's
    # dock (ubuntu-dock / dash-to-dock) reads this same key.
    $_runas python3 -c '
import subprocess, ast, os, sys
app_id = "PuckUtilityApp.desktop"
env = os.environ.copy()
def gs(*a):
    return subprocess.run(["gsettings", *a], capture_output=True, text=True, env=env)
r = gs("get", "org.gnome.shell", "favorite-apps")
if r.returncode != 0:
    sys.exit(0)
try:
    apps = ast.literal_eval(r.stdout.strip())
    assert isinstance(apps, list)
except Exception:
    sys.exit(0)
if app_id not in apps:
    apps.append(app_id)
    gs("set", "org.gnome.shell", "favorite-apps", str(apps))
' 2>/dev/null || true
}

for _b in /run/user/[0-9]*/bus; do
    [ -S "$_b" ] || continue
    _u=$(basename "$(dirname "$_b")")
    [ "$_u" -ge 1000 ] 2>/dev/null || continue
    integrate_for_user "$_u" || true
done

# The v1.2.x install-ubuntu.sh left a per-user menu entry,
# ~/.local/share/applications/PuckUtilityApp.desktop, launching
# /usr/local/bin/PuckUtilityApp. A per-user entry shadows this package's
# (XDG precedence), so the menu and the dock kept starting the old install.
# Every user, logged in or not; only that entry (its Exec line), and removed
# as the user (see integrate_for_user).
getent passwd | while IFS=: read -r _user _ _uid _ _ _home _; do
    [ "$_uid" -ge 1000 ] 2>/dev/null || continue
    _le="${_home}/.local/share/applications/PuckUtilityApp.desktop"
    [ -f "$_le" ] && [ ! -L "$_le" ] || continue
    grep -q '^Exec=/usr/local/bin/PuckUtilityApp' "$_le" || continue
    runuser -u "$_user" -- rm -f "$_le" || true
done

exit 0
POSTINST
    chmod 755 "${DEB_ROOT}/DEBIAN/postinst"

    # --- DEBIAN/postrm ------------------------------------------------------
    cat > "${DEB_ROOT}/DEBIAN/postrm" << 'POSTRM'
#!/bin/bash
set -e
# Remove Desktop shortcut for all users who have one
for home in /home/*; do
    rm -f "${home}/Desktop/PuckUtilityApp.desktop"
done
# Unpin from the dock for every live session so no dead icon lingers (only on
# remove/purge, not upgrade -- "$1" is "upgrade" when dpkg is replacing us).
if [ "$1" != "upgrade" ]; then
    for _b in /run/user/[0-9]*/bus; do
        [ -S "$_b" ] || continue
        _u=$(basename "$(dirname "$_b")")
        [ "$_u" -ge 1000 ] 2>/dev/null || continue
        _user=$(getent passwd "$_u" | cut -d: -f1)
        [ -n "$_user" ] || continue
        runuser -u "$_user" -- env "DBUS_SESSION_BUS_ADDRESS=unix:path=${_b}" \
            "XDG_RUNTIME_DIR=/run/user/${_u}" python3 -c '
import subprocess, ast, os, sys
app_id = "PuckUtilityApp.desktop"
env = os.environ.copy()
def gs(*a):
    return subprocess.run(["gsettings", *a], capture_output=True, text=True, env=env)
r = gs("get", "org.gnome.shell", "favorite-apps")
if r.returncode != 0:
    sys.exit(0)
try:
    apps = ast.literal_eval(r.stdout.strip())
    assert isinstance(apps, list)
except Exception:
    sys.exit(0)
if app_id in apps:
    gs("set", "org.gnome.shell", "favorite-apps", str([a for a in apps if a != app_id]))
' 2>/dev/null || true
    done
fi
systemctl daemon-reload || true
if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database -q /usr/share/applications || true
fi
if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -f -t /usr/share/icons/hicolor || true
fi
exit 0
POSTRM
    chmod 755 "${DEB_ROOT}/DEBIAN/postrm"

    dpkg-deb --build --root-owner-group "${DEB_ROOT}"
    echo "Built: ${DEB_ROOT}.deb"

    # --- CAN adapter support packages ---------------------------------------
    bash scripts/build-can-debs.sh "${DEB_VERSION}" build/deb

    # --- self-extracting installer ------------------------------------------
    if [ "$FORMAT" = "installer" ]; then
        RUN_NAME="PuckUtilityApp-lin-${VERSION}-installer.run"
        RUN_OUT="build/${RUN_NAME}"
        PAYLOAD_DIR="build/lin/.installer-payload"
        rm -rf "${PAYLOAD_DIR}"
        mkdir -p "${PAYLOAD_DIR}/debs"
        sed "s/@VERSION@/${DEB_VERSION}/g" scripts/linux-installer/install.sh \
            > "${PAYLOAD_DIR}/install.sh"
        chmod 755 "${PAYLOAD_DIR}/install.sh"
        cp "${DEB_ROOT}.deb" \
           "build/deb/puck-can-common_${DEB_VERSION}_all.deb" \
           "build/deb/puck-can-peak_${DEB_VERSION}_all.deb" \
           "build/deb/puck-can-canable_${DEB_VERSION}_all.deb" \
           "${PAYLOAD_DIR}/debs/"
        PAYLOAD="build/lin/.installer-payload.tar.gz"
        tar -czf "${PAYLOAD}" -C "${PAYLOAD_DIR}" --owner=0 --group=0 .
        SHA=$(sha256sum "${PAYLOAD}" | cut -d' ' -f1)
        # The payload starts on the line after the stub's last line.
        SKIP=$(( $(wc -l < scripts/linux-installer/stub.sh) + 1 ))
        sed -e "s/@VERSION@/${DEB_VERSION}/g" -e "s/@NAME@/${RUN_NAME}/g" \
            -e "s/@SKIP@/${SKIP}/" -e "s/@SHA256@/${SHA}/" \
            scripts/linux-installer/stub.sh > "${RUN_OUT}"
        cat "${PAYLOAD}" >> "${RUN_OUT}"
        chmod 755 "${RUN_OUT}"
        rm -rf "${PAYLOAD_DIR}" "${PAYLOAD}"
        echo "Built: ${RUN_OUT}"
    fi

fi
