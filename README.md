# SYNC 3.4 CarPlay Cluster Directions

Shows Apple Maps (CarPlay) turn-by-turn directions in the instrument cluster of a Ford Focus Mk4 with SYNC 3.4, the same way Ford's built-in navigation does: arrow and distance, the street name and shrinking bar in the centre view from about 400 m, distance to destination, and the arrival screen.

Tested on a Focus Mk4 wagon with the fully digital cluster (SYNC 3.4, FMods Tools 3.4). Not yet tested on the hybrid analog cluster.

## Install

Requirements: SYNC 3 jailbroken with FMods (Jailbreak + FMods USB Installer), and **FMods Tools 3.0 or newer** (3.4 recommended). The mod uses the Tools' start-up launcher.

1. Copy the contents of `mod/install/` (the `DONTINDX.MSA` file and the `SyncMyMod` folder) onto an empty USB stick.
2. With the engine off, plug in the stick, then start the car.
3. Wait for the FMods progress screen to finish, then remove the stick. SYNC reboots.

The iPhone can be connected before or after SYNC starts.

### About the installation screen

The install and uninstall sticks use FMods' standard installer screen (`instutility`, part of FMods Tools), the same one every FMods mod uses. Its splash image, credited to Au{R}oN / A-TEAM, is built into FMods Tools and can't be changed by a mod. On top of it, this mod adds a line of text naming the mod and its author:

> CarPlay Cluster Directions v1.0 - Developed by EliAnt

The mod itself was created by EliAnt. FMods supplies only the installer screen and the start-up launcher it relies on.

## Uninstall

Do the same with `mod/uninstall/`. It removes the bridge and the start-up script, restores the original iPhone settings template from the backup taken at install, and removes the `CARPLAY_CLUSTER` entry from the installed-mods list.

To pause the mod without uninstalling it, create `/fs/rwdata/fmods/mods/carplay_cluster/disabled`.

## What it changes on SYNC

| Item | Location |
|---|---|
| Bridge program | `/fs/mp/apps/carplay_cluster/cpnav` |
| Start-up script (run by FMods' launcher) | `/fs/mp/scripts/fmods/carplay_cluster.sh` |
| Route guidance turned on for CarPlay | marked block appended to `/fs/mp/etc/mm/iap2_device_static.cfg` |
| Backup of the original template | `/fs/rwdata/fmods/mods/carplay_cluster/` |
| Mod entry | `CARPLAY_CLUSTER` in `/fs/mp/etc/installed_mods.txt` |
| Log (in RAM, capped at 1 MB) | `/tmp/carplay_cluster.log` |

## How it works

1. **Get the directions.** SYNC's iPhone driver (mm-ipod) can already receive Apple's iAP2 route guidance, but Ford leaves it switched off. Adding `[gdisplay]` and `[guidance]` sections to the iPhone settings makes the iPhone send each maneuver, distance and road name, which mm-ipod publishes under `/pps/services/multimedia/ipod-cp/guidance*`.
2. **Translate them.** `cpnav` reads those, converts Apple's maneuver types into Ford's cluster symbols, and sends them to the cluster program (`VS_ClusterProxyServer`) by two routes:
   - **Android Auto's route:** arrows, distance, and next street, sent through `MM_GalService` (Ford's Android Auto service).
   - **Ford nav's own route:** distance and time to destination, sent straight to the cluster program. Android Auto's route can't carry this.
3. **Match Ford nav's behaviour.** A recording of Ford nav's traffic to the cluster showed three things the bridge copies:
   - Under ~400 m, Ford sends the distance with unit code 4 instead of 5. That's what switches the cluster to the centre view with the street name.
   - The destination message is the arrival screen, so Ford sends it once, on arrival.
   - Ford always sends the current street blank.

Full reverse-engineering notes are in [`docs/NOTES.md`](docs/NOTES.md).

## Repository layout

| Path | Contents |
|---|---|
| `mod/install`, `mod/uninstall` | Ready-to-copy USB stick contents |
| `src/cpnav.c` | The bridge |
| `src/pas_app_stubs.c` | The entry points and settings blocks that Ford's framework library expects every program to provide |
| `src/stub/ns.c` | Link-time stand-in for Ford's `libNS_FrameworkUnified.so` |
| `src/build.sh` | Build script |
| `tools/logmask.c` | Diagnostic: switches on the cluster program's detailed logging (in RAM only) |
| `test-sticks/` | Scripts from the test sticks used during development |

## Building

The toolchain is a cross-compiler for QNX 6.5 on ARMv7 (softfp). It was built from:
- binutils 2.42 (Ubuntu source package);
- GCC 11.2 from [bigunclemax/gcc](https://github.com/bigunclemax/gcc), commit `a07570b`;
- the `qnx_6.5_sysroot-master` sysroot.

binutils configure line:

```
../configure LDFLAGS=--static --target=arm-fmods-nto-qnx6.5.0eabi --disable-nls --enable-lto \
  --disable-gdb --disable-gdbserver --disable-sim --disable-gprofng --prefix=$PREFIX
```

GCC configure line:

```
../configure --target=arm-fmods-nto-qnx6.5.0eabi --with-sysroot=$SYSROOT --prefix=$PREFIX \
  --with-float=softfp --with-arch=armv7-a --with-fpu=vfpv3 --enable-threads=posix --enable-languages=c++ \
  --enable-__cxa_atexit --with-default-libstdcxx-abi=gcc4-compatible --enable-shared --enable-static \
  --enable-multilib --disable-libgomp --disable-tls --disable-libssp --disable-libstdcxx-pch \
  --disable-libsanitizer --disable-nls --disable-werror --enable-gnu-indirect-function=no --disable-bootstrap
```

Then build the bridge and the diagnostic tool:

```
PATH=$PREFIX/bin:$PATH SYSROOT=/path/to/qnx_6.5_sysroot-master sh src/build.sh
```

This produces `src/cpnav`, identical to the binary in `mod/install/SyncMyMod/files/apps/`.

## Credits

- FMods Tools and the USB installer: Au{R}oN / A-TEAM ([fmods.net](https://fmods.net)).
- The QNX GCC port: bigunclemax.
