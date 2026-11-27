#!/bin/sh
# CarPlay Cluster Directions v1.0 - FMods mod
# Shows Apple Maps (CarPlay) turn-by-turn directions in the SYNC 3.4 instrument cluster.
# Requires FMods Tools 3.0 or newer (for the boot launcher).
MODNAME="CARPLAY_CLUSTER"
FANCYNAME="CarPlay Cluster Directions"
VERSION="1.0"
AUTHOR="EliAnt"
PATH=/fs/rwdata/dev:$PATH
SELF_DIR=$(cd "$(dirname "$0")" 2>/dev/null && pwd)
case "$SELF_DIR" in /fs/usb*/SyncMyMod) ;; *) SELF_DIR=/fs/usb0/SyncMyMod ;; esac
FILES_DIR="$SELF_DIR/files"
USBROOT=$(dirname "$SELF_DIR")
DISPLAY=/fs/tmpfs/status
POPUP=/tmp/popup.txt
TEMPLATE=/fs/mp/etc/mm/iap2_device_static.cfg
DATA=/fs/rwdata/fmods/mods/carplay_cluster
LOG="$SELF_DIR/install_log.txt"
log() { echo "[$(date +%H:%M:%S)] $1" >> "$LOG"; }
output() { echo "${1}" > "$DISPLAY"; log "$1"; sleep "${2}"; }
progress() { echo "PROGRESS ${1}" > "$DISPLAY"; }
abort() { log "ABORT: $1"; echo "$1" > "$POPUP"; utserviceutility popup "$POPUP"; exit 0; }
installationTerminated() { while [ -e "$USBROOT" ]; do sleep 1; done; output "REBOOT" 3; exit 0; }

# FMods Tools 3.0+ provides the boot launcher (/fs/mp/scripts/launch/launch_fmodslauncher.sh).
# Older Tools versions record themselves as MODS_TOOLS_x.y, newer as FMODS_TOOLS_x.y.
LINE=$(grep "MODS_TOOLS" /fs/rwdata/dev/mods_tools.txt 2>/dev/null | head -1)
log "mods_tools.txt: [$LINE]; launcher: $(ls /fs/mp/scripts/launch/launch_fmodslauncher.sh 2>&1)"
if [ ! -f /fs/mp/scripts/launch/launch_fmodslauncher.sh ]; then
  abort "FMods Tools 3.0 or newer is needed (found: ${LINE:-none}). Install FMods Tools v3.4 first, then run this stick again."
fi
[ -f "$TEMPLATE" ] || abort "iPhone settings template not found. Installation aborted."

instutility &
sleep 2
# FMods' standard installer screen (its own branding image) with a line naming this mod and its author
output "DEV ${FANCYNAME} v${VERSION} - Developed by ${AUTHOR}" 2

progress 10
output "Saving a backup of the original iPhone settings template..." 1
mkdir -p "$DATA"
[ -f "$DATA/iap2_device_static.cfg.orig" ] || cp "$TEMPLATE" "$DATA/iap2_device_static.cfg.orig"
rm -f "$DATA/disabled"

progress 25
output "Setting RW permissions to FS..." 1
remount_rw.sh
sleep 1

progress 40
output "Copying the bridge program..." 1
mkdir -p /fs/mp/apps/carplay_cluster
cp "$FILES_DIR/apps/cpnav" /fs/mp/apps/carplay_cluster/cpnav
chmod 755 /fs/mp/apps/carplay_cluster/cpnav

progress 55
output "Adding the start-up script..." 1
mkdir -p /fs/mp/scripts/fmods
cp "$FILES_DIR/shell/carplay_cluster.sh" /fs/mp/scripts/fmods/carplay_cluster.sh
chmod 755 /fs/mp/scripts/fmods/carplay_cluster.sh

progress 70
output "Enabling CarPlay route guidance..." 1
if ! grep -q "BEGIN CARPLAY_CLUSTER" "$TEMPLATE"; then
  cat "$FILES_DIR/other/guidance_block.cfg" >> "$TEMPLATE"
fi
grep -q "BEGIN CARPLAY_CLUSTER" "$TEMPLATE" && log "template patched" || log "template patch FAILED"

progress 80
if ! grep -q "^${MODNAME}\$" /fs/mp/etc/installed_mods.txt 2>/dev/null; then
  output "Adding mod entry..." 1
  echo ${MODNAME} >> /fs/mp/etc/installed_mods.txt
fi

progress 90
output "Setting RO permissions to FS..." 1
remount_ro.sh
sync; sync; sync

progress 100
output "Installation completed. Please remove the USB stick to reboot." 1
installationTerminated
