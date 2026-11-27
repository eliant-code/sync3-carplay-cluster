#!/bin/sh
# CarPlay Cluster Directions - started at every boot by FMods' launcher.
# To pause it without uninstalling: create /fs/rwdata/fmods/mods/carplay_cluster/disabled
DIR=/fs/rwdata/fmods/mods/carplay_cluster
[ -f "$DIR/disabled" ] && exit 0
BIN=/fs/mp/apps/carplay_cluster/cpnav
LOG=/tmp/carplay_cluster.log
export LD_LIBRARY_PATH=/apps/lib:/fs/mp/apps/usr/lib:/fs/mp/usr/lib:$LD_LIBRARY_PATH
echo "[boot] $(date)" >> "$LOG"

# Safety net: if this boot's iPhone settings lack route guidance, add it.
# (Normally it is already there from the patched template.)
f=/tmp/iap2_device.cfg
i=0; while [ ! -f "$f" ] && [ $i -lt 60 ]; do sleep 1; i=$((i+1)); done
if [ -f "$f" ] && ! grep -q '^\[guidance\]' "$f"; then
  cat >> "$f" <<'CFG'

[gdisplay]
component=name::Instrument Cluster,maxcrn::64,maxdn::64,maxamrn::64,maxmd::64,maxgmc::5

[guidance]
enable=yes
component=1
CFG
  echo "[boot] added guidance to $f (template not picked up; replug iPhone if it was already connected)" >> "$LOG"
else
  echo "[boot] guidance already enabled" >> "$LOG"
fi

# Run the bridge; restart it a few times if it ever stops.
n=0
while [ $n -lt 5 ]; do
  "$BIN" "$LOG" --run 0
  n=$((n+1)); echo "[boot] bridge stopped, restart $n" >> "$LOG"
  sleep 15
done
