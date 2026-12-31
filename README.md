<img src="assets/icon.png" width="112" align="right" alt="">

# ArduPilot SITL (prebuilt, Windows + Linux + macOS)

Run ArduPilot Copter or Plane SITL without building anything: install the app, or clone and run one script, and
connect a GCS.

## Install

| | |
|---|---|
| **Windows** 10, 11 | [ArduPilot-SITL-Setup.exe](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-Setup.exe) |
| **macOS** 14 or later, Apple silicon | [ArduPilot-SITL-macOS-arm64.dmg](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-macOS-arm64.dmg) |
| **macOS** 14 or later, Intel | [ArduPilot-SITL-macOS-x86_64.dmg](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-macOS-x86_64.dmg) |
| **Ubuntu** 22.04 or later, **Debian** 12 or later (x86-64) | [ArduPilot-SITL-Linux-x86_64.deb](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-Linux-x86_64.deb) |
| Other **Linux** (x86-64) | [ArduPilot-SITL-Linux-x86_64.tar.gz](https://github.com/MohammadAdib/ardupilot-sitl/releases/latest/download/ArduPilot-SITL-Linux-x86_64.tar.gz) |

Each has the [GUI](#gui) and the Copter and Plane SITL, all from the same ArduPilot commit, needs no Python, and is
rebuilt from `main` on every push.

- **Windows**: installs for your user, without admin rights, with a Start menu entry. It isn't code-signed, so
  SmartScreen may stop it: choose **More info**, then **Run anyway**.
- **macOS**: drag the app to Applications and open it. It isn't signed with an Apple developer certificate, so macOS
  refuses the first time: open System Settings, **Privacy & Security**, and choose **Open Anyway**.
- **Linux**: `sudo apt install ./ArduPilot-SITL-Linux-x86_64.deb`, then **ArduPilot SITL** in the applications menu or
  `ardupilot-sitl`. Or unpack the `.tar.gz` anywhere and run `ardupilot-sitl` in it.

## From a clone

- **Windows**: `sitl.ps1` runs the bundled official Cygwin SITL builds from
  `firmware.ardupilot.org/Tools/MissionPlanner/sitl/{CopterStable,PlaneStable}`
  (commit in `copter/git.txt`, `plane/git.txt`).
- **Linux**: `sitl.sh` downloads the official Linux SITL build from
  `firmware.ardupilot.org/{Copter,Plane}/stable/SITL_x86_64_linux_gnu` (or `SITL_arm_linux_gnueabihf`)
  into `copter/` / `plane/` on first run (commit saved to `<vehicle>/git-linux.txt`). Needs `curl` or `wget`.
- **Raspberry Pi 5 / 64-bit ARM Linux**: there is no official prebuilt, so `sitl.sh` builds the binary from
  ArduPilot source on first run, at the same commit as the Windows binaries (one-time, roughly 15-60 min
  depending on the board). Needs `sudo apt install git python3 python3-venv g++ make`.
- **macOS**: no official prebuilt either; `sitl.sh` builds it in the same way, in a few minutes. Needs Xcode's
  command line tools (`xcode-select --install`).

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

![SITL GUI: two planes climbing out of Apollo XI in varying wind, the camera of one in the corner of the map](docs/sitl-gui.webp)

The [installers](#install) are the quickest way to get it. From a clone:

```bash
.\sitl.ps1               # Windows: either launcher, run with no arguments, opens the GUI
./sitl.sh                # Linux, macOS
```

Run with no arguments, the launchers first install what the GUI needs and is missing: Python 3 (Windows, with
`winget`) or python3 and python3-tk (Linux, with apt, dnf, pacman or zypper), plus Pillow for faster satellite
tiles, and numpy, moderngl and PyAV for the [camera](#camera). On macOS install those yourself (`brew install
python-tk`, and the packages below). The GUI itself is `sitl_gui.py` (`py sitl_gui.py` /
`python3 sitl_gui.py`), with `sitl_ui.py` and `sitl_net.py` beside it; it uses only Python 3.8+ with tkinter, and
Pillow when it's there. Only its camera (`sitl_video.py`) needs the other packages:
`pip install numpy moderngl av pillow`.

What to start is along the top, the map takes the room there is, and the panel holds the vehicles, the commands for
the selected ones, the wind, the camera and the log. The panel is beside the map in a wide window and under it in a
tall one; drag the bar between them to resize it, or double-click the bar to undo that. The wind, camera and log fold
down to their headings, which go on showing the wind, the stream and the newest message; the ones there is no room
for fold by themselves, and open again when there is. Rest the pointer on a control to see what it does. The GUI:

- starts copter/plane vehicles and swarms (**Count**) through `sitl.ps1` / `sitl.sh`, with the same options as the
  command line, after checking no other program holds a port they need; **Options** has the less common ones: spacing,
  speedup, instance, the ports a GCS uses (**GCS TCP port**, **UDP out**), **Reset parameters** (`-Wipe`) and
  **Write logs** (`-Log`). **Instance** moves on to the next free one by itself, so a vehicle started after another was
  stopped takes its place and its ports
- says so when a vehicle it started isn't sending to ground stations because a parameter saved earlier
  (`SERIAL1_PROTOCOL`) has its UDP port do something other than MAVLink; **Fix and restart** sets it back and restarts
  the vehicle, leaving its other parameters alone
- **Stop all** ends every SITL process on the computer, whoever started it (an earlier session, the command line,
  other programs), and waits until they are gone, so the next **Start** finds every instance and port free; closing
  the window stops only the vehicles it started
- finds every SITL instance on the machine however it was started (instances 0-99, through SERIAL2 TCP `5763+10N`,
  so a GCS can still use 5760 and UDP 14550) and shows them on a map with heading, trail and home, plus a list
  with mode, armed state, altitude, speed, battery and GPS; click a vehicle in either to select it, Ctrl-
  (on a Mac, Command-) or Shift-click for several
- while no vehicle is running, shows the **Home** you pick on the map (a name from the list, or coordinates typed
  and entered); the first vehicle to appear takes the map to itself
- sends mode changes, arm/disarm and a one-click takeoff to the selected vehicles (copter: GUIDED, arm, takeoff;
  plane: TAKEOFF mode and arm, climbing to the given altitude)
- stops single vehicles (**Stop vehicle**, or right-click one in the list or on the map), leaving the rest of their
  swarm flying; this works for any vehicle `sitl.ps1` / `sitl.sh` started from this folder, from the GUI or not
- sets the wind for every vehicle (`SIM_WIND_DIR`, `SIM_WIND_SPD`, `SIM_WIND_TURB`): a steady wind, a random one,
  or one that varies like real wind, shifting direction, drifting in speed and gusting every half minute or so;
  vehicles started later get the same wind
- puts a **camera** in a vehicle's nose and serves what it sees as RTSP video for a GCS or any player: analog
  480p with a noise slider, or digital 720p or 1080p (see [Camera](#camera))
- shows each vehicle's messages (PreArm failures and so on) and the launcher's output, in the **Log**

Notes:

- The mode list only offers modes that fly without sticks: SITL's throttle stick rests at minimum, so a copter put
  in LOITER, ALT_HOLD or CIRCLE sinks to the ground.
- Wind direction is where the wind blows from. SITL's default profile builds the wind up from nothing at the
  ground to full speed at 60 m (`SIM_WIND_T`, `SIM_WIND_T_ALT`). Like any parameter, the wind is saved in each
  instance's eeprom, so it is still there next launch unless changed (**Calm**) or wiped (**Reset parameters**, `-Wipe`).
- The map is Esri World Imagery (satellite) or OpenStreetMap (streets), cached in `.cache/tiles`. Tk can't decode
  Esri's JPEG tiles, so without Pillow Esri renders each tile as a PNG, which makes the first load of an area slower.
  The camera keeps its tiles in the same cache. Closing the window trims it to 300 MB, oldest downloads first.
- Each instance takes SITL RC input on UDP `5501+10N`. If another program already holds one of those ports (a ground
  station on 5601, say, which is instance 10's), that vehicle won't arm: "RC not found".
- One GUI window per vehicle: SITL serves SERIAL2 to one client at a time, so with two GUIs open (say the installed
  app and one run from a clone), each vehicle shows up in whichever connected to it first.

## Camera

![What the camera streams: digital 1080p into the sun and over mountains, analog 480p at noise 0, 40 and 80](docs/sitl-camera.webp)

**Start camera** in the GUI puts a camera in a vehicle's nose and serves what it sees as video, at
`rtsp://127.0.0.1:8554/video`: H.264, at 30 FPS unless you choose another rate. Give that address to a GCS's video
settings or to any player (`ffplay rtsp://127.0.0.1:8554/video`, VLC); several can watch at once, over UDP or TCP.
From another device, put this computer's address in place of `127.0.0.1` (the first start may bring up the
Windows Firewall question for that). The picture also shows in the corner of the map: click it for a larger one.

- The camera is on the selected vehicle, or the first one if none is selected, and follows the selection.
- With no vehicle running there is no stream: when the last one stops, players are told the stream has ended, and
  one that asks meanwhile is turned away (503). The camera stays on and the stream starts again with the next
  vehicle, so a GCS that keeps retrying the address gets its picture back by itself.
- **FPS** is 15 to 60 in steps of 5, and like the mode can be changed while it streams; the **Camera** heading
  shows the rate actually reached, which at 1080p and the highest rates depends on the computer.
- **Analog 480p**, **Digital 720p** or **Digital 1080p**, changed while it streams. Analog is a 4:3 composite-video
  picture, soft and with bleeding colours, and the **Analog noise** slider (0-100) weakens its signal as you drag:
  snow and sparkles first, then echoes, torn and rolling pictures and loss of colour, until at 100 little but
  static is left.
- The scene is Esri World Imagery over terrain heights (the open
  [Terrarium](https://registry.opendata.aws/terrain-tiles/) elevation tiles), so hills and mountains stand up as
  they do; with a sun, haze, and clouds that drift with the GUI's wind and shade the ground.
- The camera is simulated as well: a wide-angle lens with its barrel distortion, colour fringes and dark corners,
  glare and lens flare with the sun in or near the picture, auto-exposure, rolling shutter and sensor noise.

Notes:

- It needs graphics with OpenGL 3.3, and while it is on takes about 600 MB of memory and half a processor core
  (720p at 30 FPS; more at 1080p and at higher rates). Nothing of it is loaded until the first **Start camera**.
  Without a graphics card (in a virtual machine, say) it draws a coarser picture, a few times a second at best.
- The camera's height is the vehicle's height above home on top of the map's height at home, and it is kept above
  the ground it shows. SITL's own ground is level, at home's height, unless a GCS supplies it terrain data: a
  vehicle flown at a hill skims up its slope in the video instead of hitting it.
- Buildings and trees are flat: they are part of the picture on the ground. Close to the ground that picture is
  coarse (about 0.3 m to a pixel), so the view from a parked vehicle shows little detail.
- For a smooth picture the GUI asks the camera's vehicle for its attitude and position 40 times a second (on
  SERIAL2, its own link).

## Options

| Windows | Linux, macOS | Default | |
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
| | `--build` | | build the binary from source (automatic on aarch64 and macOS) |
| | `--fetch-only` | | only download or build the binary, then exit |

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
- Every push to `main` runs `.github/workflows/release.yml`: it tests the GUI (`python tests/test_gui.py`, which needs
  no SITL and leaves running ones alone) on Windows, Linux and macOS; PyInstaller turns `sitl_gui.py`, the modules
  beside it and the libraries the camera needs into a program; and Inno Setup (`installer/ardupilot-sitl.iss`) or
  `installer/package.sh` packs it with the SITL builds, which for Linux and macOS are built there at the commit of the
  bundled Windows ones. Each result is installed and tried out (`sitl_check.py`: a plane is started, shown on the
  map and stopped, and its camera streamed), and if all pass, the one `latest` release gets them (its tag moves to the
  new commit, so the download links never change).
- The installed app keeps SITL's `runN` folders and the map cache in `%LOCALAPPDATA%\Programs\ArduPilot SITL` on Windows
  (its own folder; uninstalling removes them), `~/Library/Application Support/ArduPilot SITL` on macOS and
  `~/.local/share/ardupilot-sitl` on Linux. `SITL_DATA` names another folder, for `sitl.sh` as well.
- The icon is drawn by `assets/make_icon.py` (needs Pillow), which writes `assets/icon.png` and `assets/icon.ico`.

## License

[0BSD](LICENSE): use it, change it, share it, sell it. No credit needed. Pull requests are welcome and come in under
the same terms.

That is for what was made here: the launchers, the GUI, the camera, the packaging and the icon. The rest keeps its own
license:

- ArduPilot is [GPLv3](copter/COPYING.txt): the SITL builds in `copter/` and `plane/`, their `.parm` files and
  `autotest/locations.txt`. The source is [ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot) at the commit in
  `git.txt`.
- The Cygwin DLLs beside the Windows builds, and the libraries packed into the installers (among them x264, which is
  GPL), are open source under their own terms.
