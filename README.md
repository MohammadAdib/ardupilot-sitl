<img src="assets/icon.png" width="112" align="right" alt="">

# ArduPilot SITL (prebuilt, Windows + Linux)

Run ArduPilot Copter or Plane SITL without building anything: clone, run one script, connect a GCS.

**Windows installer: [ArduPilot-SITL-Setup.exe](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-Setup.exe)**,
rebuilt from `main` on every push. It installs the [GUI](#gui) and the Copter and Plane SITL for your user, with a
Start menu entry, and needs neither admin rights nor Python. The installer isn't code-signed, so Windows SmartScreen
may stop it: choose **More info**, then **Run anyway**.

- **Windows**: `sitl.ps1` runs the bundled official Cygwin SITL builds from
  `firmware.ardupilot.org/Tools/MissionPlanner/sitl/{CopterStable,PlaneStable}`
  (commit in `copter/git.txt`, `plane/git.txt`).
- **Linux**: `sitl.sh` downloads the official Linux SITL build from
  `firmware.ardupilot.org/{Copter,Plane}/stable/SITL_x86_64_linux_gnu` (or `SITL_arm_linux_gnueabihf`)
  into `copter/` / `plane/` on first run (commit saved to `<vehicle>/git-linux.txt`). Needs `curl` or `wget`.
- **Raspberry Pi 5 / 64-bit ARM Linux**: there is no official prebuilt, so `sitl.sh` builds the binary from
  ArduPilot source on first run, at the same commit as the Windows binaries (one-time, roughly 15-60 min
  depending on the board). Needs `sudo apt install git python3 python3-venv g++ make`.

Both scripts use the same default params (`copter/copter.parm`, `plane/plane.parm`), ports and run directories.

## Windows (PowerShell)

```powershell
git clone https://github.com/MohammadAdib/ardupilot-sitl
cd ardupilot-sitl
# once per machine, if scripts are blocked:
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned

.\sitl.ps1                          # no arguments: the GUI
.\sitl.ps1 copter
.\sitl.ps1 plane -Home "Apollo XI"
.\sitl.ps1 copter -Instance 1 -Speedup 5 -Wipe
.\sitl.ps1 copter -Log
.\sitl.ps1 copter -Swarm 5
.\sitl.ps1 plane -TcpPort 6000 -UdpOut 127.0.0.1:14551
```

## Linux (bash)

```bash
git clone https://github.com/MohammadAdib/ardupilot-sitl
cd ardupilot-sitl

./sitl.sh                           # no arguments: the GUI
./sitl.sh copter
./sitl.sh plane --home "Apollo XI"
./sitl.sh copter --instance 1 --speedup 5 --wipe
./sitl.sh copter --log
./sitl.sh copter --swarm 5
./sitl.sh plane --tcp-port 6000 --udp-out 127.0.0.1:14551
```

## GUI

![SITL GUI: two planes circling and three copters hovering at Apollo XI, in varying wind](docs/sitl-gui.png)

On Windows, the [installer](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-Setup.exe)
is the quickest way to get it. From a clone:

```bash
.\sitl.ps1               # Windows: either launcher, run with no arguments, opens the GUI
./sitl.sh                # Linux
```

Run with no arguments, the launchers first install what the GUI needs and is missing: Python 3 (Windows, with
`winget`) or python3 and python3-tk (Linux, with apt, dnf, pacman or zypper), plus Pillow for faster satellite
tiles. The GUI itself is `sitl_gui.py` (`py sitl_gui.py` / `python3 sitl_gui.py`); it uses only Python 3.8+
with tkinter, and Pillow when it's there. It:

- starts copter/plane vehicles and swarms through `sitl.ps1` / `sitl.sh`, with the same options as the command
  line, including the ports a GCS uses (**GCS TCP port**, **UDP out**), after checking no other program holds a
  port they need
- **Stop all** ends every SITL process on the computer, whoever started it (an earlier session, the command line,
  other programs), and waits until they are gone, so the next **Start** finds every instance and port free; closing
  the window stops only the vehicles it started
- finds every SITL instance on the machine however it was started (instances 0-99, through SERIAL2 TCP `5763+10N`,
  so a GCS can still use 5760 and UDP 14550) and shows them on a map with heading, trail and home, plus a list
  with mode, armed state, altitude, speed, battery and GPS
- sends mode changes, arm/disarm and a one-click takeoff to the selected vehicles (copter: GUIDED, arm, takeoff;
  plane: TAKEOFF mode and arm, climbing to the given altitude)
- stops single vehicles (**Stop vehicle**, or right-click one in the list or on the map), leaving the rest of their
  swarm flying; this works for any vehicle `sitl.ps1` / `sitl.sh` started from this folder, from the GUI or not
- sets the wind for every vehicle (`SIM_WIND_DIR`, `SIM_WIND_SPD`, `SIM_WIND_TURB`): a steady wind, a random one,
  or one that varies like real wind, shifting direction, drifting in speed and gusting every half minute or so;
  vehicles started later get the same wind
- shows each vehicle's messages (PreArm failures and so on) and the launcher output

Notes:

- The mode list only offers modes that fly without sticks: SITL's throttle stick rests at minimum, so a copter put
  in LOITER, ALT_HOLD or CIRCLE sinks to the ground.
- Wind direction is where the wind blows from. SITL's default profile builds the wind up from nothing at the
  ground to full speed at 60 m (`SIM_WIND_T`, `SIM_WIND_T_ALT`). Like any parameter, the wind is saved in each
  instance's eeprom, so it is still there next launch unless changed (Calm) or wiped (`-Wipe`).
- The map is Esri World Imagery (satellite) or OpenStreetMap (streets), cached in `.cache/tiles`. Tk can't decode
  Esri's JPEG tiles, so without Pillow Esri renders each tile as a PNG, which makes the first load of an area slower.
- Each instance takes SITL RC input on UDP `5501+10N`. If another program already holds one of those ports (a ground
  station on 5601, say, which is instance 10's), that vehicle won't arm: "RC not found".
- One GUI window per vehicle: SITL serves SERIAL2 to one client at a time, so with two GUIs open (say the installed
  app and one run from a clone), each vehicle shows up in whichever connected to it first.

## Options

| Windows | Linux | Default | |
|---|---|---|---|
| `copter` / `plane` | `copter` / `plane` | plane | the vehicle, first; with no arguments at all, the GUI opens instead |
| `-Model` | `--model` | `quad` / `plane` | any SITL model, e.g. `hexa`, `octa`, `quadplane` |
| `-Home` | `--home` | Apollo XI | `lat,lon,alt,hdg` or a name from `autotest/locations.txt` |
| `-Speedup` | `--speedup` | 1 | |
| `-Instance N` | `--instance N` | 0 | shifts all ports by 10*N; separate eeprom/logs in `<vehicle>/runN` |
| `-Swarm N` | `--swarm N` | 1 | launch N vehicles at once (see [Swarms](#swarms)) |
| `-Spacing M` | `--spacing M` | 10 | metres between swarm vehicles |
| `-Wipe` | `--wipe` | | reset params to defaults |
| `-Log` | `--log` | off | write dataflash logs (`.BIN`) to `<vehicle>/runN/logs`; off by default since they grow by tens of MB per flight |
| `-WaitForGcs` | `--wait-for-gcs` | | hold boot until something connects on TCP |
| `-UdpOut` | `--udp-out` | `127.0.0.1:14550+10N` (swarm: `127.0.0.1:14550` for all) | `host:port` to stream MAVLink to; `''` or `off` to disable |
| `-TcpPort` | `--tcp-port` | `5760+10N` | the TCP port a GCS connects to (SERIAL0), 1024-65535; each further swarm vehicle +10 |
| `-ExtraArgs a,b` | `-- a b` | | passed straight to the SITL binary |
| | `--bin PATH` | downloaded binary | use your own build, e.g. `ardupilot/build/sitl/bin/arducopter` |
| | `--update` | | re-download the Linux binary |
| | `--build` | | build the Linux binary from source (automatic on aarch64) |

## Swarms

`-Swarm N` / `--swarm N` starts N vehicles from one command:

- instances `I .. I+N-1` (`I` = `-Instance`, default 0), each with its own ports, eeprom and `<vehicle>/runN`
- MAVLink system ID = instance + 1, so a GCS shows them as separate vehicles
- vehicle 0 at `-Home`, the rest lined up ahead of it along the home heading, `-Spacing` (10 m) apart,
  all facing the home heading (on a runway location like `Apollo XI`, planes line up on the runway)
- all vehicles send MAVLink to UDP `127.0.0.1:14550` (or `-UdpOut`), so one GCS (QGroundControl, Mission Planner)
  sees the whole swarm; vehicle N is also on TCP `5760+10N` (with `-TcpPort P`: P, P+10, P+20, ...)
- output goes to `<vehicle>/runN/sitl.log`; Ctrl+C stops every vehicle (the GUI can also stop them one at a time)

```bash
./sitl.sh plane --swarm 3 --home "Apollo XI" --spacing 20
```

Running several separate `--instance N` launches by hand also works, but they all share sysid 1 and spawn on
the same spot unless you pass `-- --sysid N` and different `--home` values.

## Connecting

Connect a GCS to TCP `127.0.0.1:5760` (+10N) or listen on UDP `14550` (+10N). TCP 5763 (+10N) is SERIAL2.
`-TcpPort` / `--tcp-port` moves the TCP port and `-UdpOut` / `--udp-out` the UDP stream (another port, another
machine's address, or `off`); the GUI has both as **GCS TCP port** and **UDP out**. SERIAL2 stays put, so the GUI
still finds the vehicles.

Named locations are resolved by the scripts themselves: the binary only reads the `locations.txt` compiled into it.

## Notes

- Dataflash logging is off by default: unless `-Log` / `--log` is given, the scripts also load `nolog.parm`
  (`LOG_BACKEND_TYPE 0`), so nothing is written to `<vehicle>/runN/logs`. A `LOG_BACKEND_TYPE` you set from a GCS
  is saved to eeprom and takes precedence; `-Wipe` clears it.
- The Linux "stable" build may be a different commit from the bundled Windows build; check `git.txt` against `git-linux.txt`.
- The source build lives in `.build/ardupilot`; if it is interrupted, rerun the same command to resume.
- `sitl.sh` also accepts the `sitl.ps1` spellings (`-Home`, `-Speedup`, `-WaitForGcs`, ...).
- Inside WSL, use `sitl.sh` (native Linux build); from Windows itself, use `sitl.ps1`.
- Every push to `main` runs `.github/workflows/release.yml`: PyInstaller turns `sitl_gui.py` into an .exe, Inno Setup
  (`installer/ardupilot-sitl.iss`) packs it with the SITL builds, and the one `latest` release gets the new installer
  (its tag moves to the new commit, so the download link never changes). The installed app keeps SITL's `runN`
  folders and the map cache in its own folder, `%LOCALAPPDATA%\Programs\ArduPilot SITL`; uninstalling removes them.
- The icon is drawn by `assets/make_icon.py` (needs Pillow), which writes `assets/icon.png` and `assets/icon.ico`.
