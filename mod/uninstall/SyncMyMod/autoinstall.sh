#!/bin/sh
# CarPlay Cluster Directions v1.0 - UNINSTALLER. Puts everything back as it was.
MODNAME="CARPLAY_CLUSTER"
FANCYNAME="CarPlay Cluster Directions (uninstall)"
VERSION="1.0"
AUTHOR="EliAnt"
PATH=/fs/rwdata/dev:$PATH
SELF_DIR=$(cd "$(dirname "$0")" 2>/dev/null && pwd)
case "$SELF_DIR" in /fs/usb*/SyncMyMod) ;; *) SELF_DIR=/fs/usb0/SyncMyMod ;; esac
USBROOT=$(dirname "$SELF_DIR")
DISPLAY=/fs/tmpfs/status
TEMPLATE=/fs/mp/etc/mm/iap2_device_static.cfg
DATA=/fs/rwdata/fmods/mods/carplay_cluster
LOG="$SELF_DIR/uninstall_log.txt"
log() { echo "[$(date +%H:%M:%S)] $1" >> "$LOG"; }
output() { echo "${1}" > "$DISPLAY"; log "$1"; sleep "${2}"; }
progress() { echo "PROGRESS ${1}" > "$DISPLAY"; }
installationTerminated() { while [ -e "$USBROOT" ]; do sleep 1; done; output "REBOOT" 3; exit 0; }

instutility &
sleep 2
# FMods' standard installer screen (its own branding image) with a line naming this mod and its author
output "DEV ${FANCYNAME} v${VERSION} - Developed by ${AUTHOR}" 2

progress 20
output "Setting RW permissions to FS..." 1
remount_rw.sh
sleep 1

progress 35
output "Removing the start-up script and bridge program..." 1
rm -f /fs/mp/scripts/fmods/carplay_cluster.sh
rm -f /fs/mp/apps/carplay_cluster/cpnav
rmdir /fs/mp/apps/carplay_cluster 2>/dev/null

progress 55
output "Restoring the iPhone settings template..." 1
if [ -f "$DATA/iap2_device_static.cfg.orig" ]; then
  cp "$DATA/iap2_device_static.cfg.orig" "$TEMPLATE" && log "template restored from backup"
elif grep -q "BEGIN CARPLAY_CLUSTER" "$TEMPLATE"; then
  awk '/^# BEGIN CARPLAY_CLUSTER/{skip=1} !skip{print} /^# END CARPLAY_CLUSTER/{skip=0}' "$TEMPLATE" > /tmp/tpl.$$ && cp /tmp/tpl.$$ "$TEMPLATE" && rm -f /tmp/tpl.$$
  log "template block removed"
fi
grep -q "CARPLAY_CLUSTER" "$TEMPLATE" && log "WARNING: block still in template" || log "template clean"

progress 75
output "Removing mod entry..." 1
if [ -f /fs/mp/etc/installed_mods.txt ]; then
  grep -v "^${MODNAME}\$" /fs/mp/etc/installed_mods.txt > /tmp/mods.$$
  cp /tmp/mods.$$ /fs/mp/etc/installed_mods.txt; rm -f /tmp/mods.$$
fi

progress 90
output "Setting RO permissions to FS..." 1
remount_ro.sh
sync; sync; sync
rm -rf "$DATA"

progress 100
output "Uninstall completed. Please remove the USB stick to reboot." 1
installationTerminated
