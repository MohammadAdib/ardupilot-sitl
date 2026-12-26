#!/usr/bin/env bash
# Launch ArduPilot SITL on Linux or macOS for copter or plane (counterpart of sitl.ps1).
#
#   ./sitl.sh                                      # no arguments: open the GUI (sitl_gui.py)
#   ./sitl.sh --speedup 2                          # options without a vehicle: a plane
#   ./sitl.sh copter
#   ./sitl.sh plane --speedup 5
#   ./sitl.sh copter --instance 1 --wipe
#   ./sitl.sh copter --log
#   ./sitl.sh copter --model hexa --home "37.4133,-121.9967,10,0"
#   ./sitl.sh plane --home "Apollo XI"
#   ./sitl.sh copter --swarm 5
#   ./sitl.sh plane --swarm 3 --home "Apollo XI" --spacing 20
#   ./sitl.sh copter -- --some-sitl-flag value     # args after -- go to the binary
#
# sitl.ps1-style flags work too: ./sitl.sh plane -Home "Apollo XI" -Speedup 5
#
# The bundled .exe files are Windows-only, so on first run this downloads the
# official Linux SITL build from firmware.ardupilot.org into <vehicle>/. Where no
# prebuilt runs (e.g. 64-bit Raspberry Pi OS) it builds one from ArduPilot source
# at the commit in <vehicle>/git.txt; so it does on macOS, for which there is no
# prebuilt at all. --bin PATH uses your own build instead.
#
# What it writes (runN folders, downloaded and built binaries) goes beside this script, or
# into $SITL_DATA if that is set: the installed app is in a folder it can't write to.
# Runs in bash 3.2, which is what macOS has.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
data="${SITL_DATA:-$root}"

usage() {
  cat <<EOF
Usage: $0 [copter|plane] [options] [-- extra SITL args]
  (sitl.ps1-style -Home, -Speedup, -WaitForGcs ... also accepted)
  The vehicle defaults to plane. With no arguments at all, opens the GUI (sitl_gui.py).

  --model M         SITL physics model (default: quad for copter, plane for plane)
  --home LOC        lat,lon,alt,hdg or a name from autotest/locations.txt (default: Apollo XI)
  --speedup N       simulation speedup (default: 1)
  --instance N      shifts all ports by 10*N; separate eeprom/logs in <vehicle>/runN (default: 0)
  --swarm N         launch N vehicles (instances N0..N0+N-1, sysid = instance+1), lined up
                    ahead of --home along its heading
  --spacing M       metres between swarm vehicles (default: 10)
  --wipe            reset parameters/eeprom to defaults
  --log             write dataflash logs (.BIN) to <vehicle>/runN/logs (default: off)
  --udp-out ADDR    extra MAVLink UDP stream (default: 127.0.0.1:14550+10N, or
                    127.0.0.1:14550 for every swarm vehicle; '' or off to disable)
  --tcp-port P      GCS TCP port (SERIAL0) of the first vehicle, +10 for each further
                    swarm vehicle (default: 5760+10N)
  --wait-for-gcs    hold boot until a GCS connects on TCP
  --bin PATH        use this SITL binary instead of the downloaded one
  --update          re-download the Linux binary
  --build           build the binary from ArduPilot source (automatic if no prebuilt exists)
  --fetch-only      only get (download or build) the binary, then exit
  -h, --help        show this help
EOF
}

die() { echo "error: $*" >&2; exit 1; }

# No arguments: open the GUI (sitl_gui.py) in its own window and return, after installing
# what it needs: Python 3.8+ with tkinter, Pillow for faster satellite map tiles, and numpy,
# moderngl and PyAV for its camera. (sitl.ps1 does the same on Windows.)
has_python() { command -v python3 >/dev/null && python3 -c 'import sys; sys.exit(sys.version_info < (3, 8))' 2>/dev/null; }
has_module() { has_python && python3 -c "import importlib.util as u, sys; sys.exit(u.find_spec('$1') is None)" 2>/dev/null; }

# Installs packages, given as their apt names, with the system package manager.
# (pip can't: Debian, Ubuntu and Raspberry Pi OS block it for the system Python.)
apt_fresh=
install_pkgs() {
  local sudo=() names=() p
  [[ $EUID -eq 0 ]] || sudo=(sudo)
  for p in "$@"; do
    if command -v apt-get >/dev/null; then names+=("$p")
    elif command -v dnf >/dev/null; then
      case "$p" in python3-tk) names+=(python3-tkinter) ;; python3-pil) names+=(python3-pillow) ;; *) names+=("$p") ;; esac
    elif command -v pacman >/dev/null; then
      case "$p" in
        python3) names+=(python) ;; python3-tk) names+=(tk) ;; python3-pil) names+=(python-pillow) ;;
        python3-*) names+=("python-${p#python3-}") ;;
      esac
    elif command -v zypper >/dev/null; then
      case "$p" in python3-pil) names+=(python3-Pillow) ;; *) names+=("$p") ;; esac
    else
      return 1
    fi
  done
  if command -v apt-get >/dev/null; then
    [[ -n $apt_fresh ]] || ${sudo[@]+"${sudo[@]}"} apt-get update -qq || return 1
    apt_fresh=1
    ${sudo[@]+"${sudo[@]}"} apt-get install -y -qq "${names[@]}"
  elif command -v dnf >/dev/null; then ${sudo[@]+"${sudo[@]}"} dnf install -y "${names[@]}"
  elif command -v pacman >/dev/null; then ${sudo[@]+"${sudo[@]}"} pacman -S --needed --noconfirm "${names[@]}"
  else ${sudo[@]+"${sudo[@]}"} zypper install -y "${names[@]}"
  fi
}

open_gui() {
  if [[ "$(uname -s)" == Darwin ]]; then
    has_module tkinter || die "the GUI needs Python 3.8+ with tkinter (brew install python-tk), or use the app:
  https://github.com/MohammadAdib/ardupilot-sitl/releases/latest"
    nohup python3 "$root/sitl_gui.py" </dev/null >/dev/null 2>&1 &
    echo "Opened the SITL GUI."
    return
  fi
  [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] ||
    die "no display to open the GUI on (an SSH session?); launch a vehicle directly instead: $0 copter"
  local need=()
  has_python || need+=(python3)
  has_module tkinter || need+=(python3-tk)
  if (( ${#need[@]} )); then
    printf '\033[36mInstalling %s for the GUI (one-time) ...\033[0m\n' "${need[*]}"
    install_pkgs "${need[@]}" || true
    has_module tkinter || die "the GUI needs Python 3.8+ with tkinter: install python3 and python3-tk, then run this again"
  fi
  if ! has_module PIL; then
    printf '\033[36mInstalling Pillow for faster satellite map tiles (one-time) ...\033[0m\n'
    install_pkgs python3-pil ||
      printf '\033[33m  Pillow did not install; the GUI works without it, satellite tiles just load slower.\033[0m\n'
  fi
  # The GUI's camera (sitl_video.py: video over RTSP) also needs numpy, moderngl and PyAV. One at a time, as a
  # distribution may not package all three; pip is the second try, where the system lets it install.
  local m
  for m in numpy moderngl av; do
    has_module "$m" && continue
    printf "\033[36mInstalling %s for the GUI's camera (one-time) ...\033[0m\n" "$m"
    install_pkgs "python3-$m" >/dev/null 2>&1 || python3 -m pip install --user --quiet "$m" >/dev/null 2>&1 || true
    has_module "$m" ||
      printf "\033[33m  %s did not install; the GUI works without it, only its camera won't start.\033[0m\n" "$m"
  done
  python3 -c 'import tkinter; tkinter.Tk().destroy()' 2>/dev/null ||
    die "tkinter can't open a window on display ${DISPLAY:-$WAYLAND_DISPLAY}"
  nohup python3 "$root/sitl_gui.py" </dev/null >/dev/null 2>&1 &
  echo "Opened the SITL GUI."
}

if [[ $# -eq 0 ]]; then
  open_gui
  exit 0
fi
vehicle=plane
case "$1" in
  copter|plane) vehicle="$1"; shift ;;
  -h|--help) usage; exit 0 ;;
  -*) ;;                                  # options but no vehicle
  *) usage >&2; die "vehicle must be 'copter' or 'plane'" ;;
esac
case "$vehicle" in
  copter) bin_name=arducopter; fw_dir=Copter; model=quad ;;
  plane)  bin_name=arduplane;  fw_dir=Plane;  model=plane ;;
esac

location='Apollo XI'   # from autotest/locations.txt, facing along the runway
speedup=1
instance=0
swarm=1
spacing=10
wipe=0
log=0
wait_gcs=0
udp_out=
udp_out_set=0
tcp_port=
bin=
update=0
build=0
fetch_only=0
extra=()

need() { [[ $# -ge 2 ]] || die "$1 needs a value"; }
while [[ $# -gt 0 ]]; do
  [[ "$1" == -- ]] && { shift; extra=("$@"); break; }
  [[ "$1" == -* ]] || { usage >&2; die "unexpected argument: $1"; }
  # Accept both GNU style (--wait-for-gcs) and sitl.ps1 style (-WaitForGcs), any case.
  key="$(printf '%s' "$1" | tr '[:upper:]' '[:lower:]')"; key="${key#-}"; key="${key#-}"; key="${key//[-_]/}"
  case "$key" in
    model)             need "$@"; model="$2"; shift 2 ;;
    home|location)     need "$@"; location="$2"; shift 2 ;;
    speedup)           need "$@"; speedup="$2"; shift 2 ;;
    instance)          need "$@"; instance="$2"; shift 2 ;;
    swarm)             need "$@"; swarm="$2"; shift 2 ;;
    spacing)           need "$@"; spacing="$2"; shift 2 ;;
    udpout)            need "$@"; udp_out="$2"; udp_out_set=1; shift 2 ;;
    tcpport)           need "$@"; tcp_port="$2"; shift 2 ;;
    bin)               need "$@"; bin="$2"; shift 2 ;;
    wipe)              wipe=1; shift ;;
    log)               log=1; shift ;;
    waitforgcs)        wait_gcs=1; shift ;;
    update)            update=1; shift ;;
    build)             build=1; shift ;;
    fetchonly)         fetch_only=1; shift ;;
    h|help|\?)         usage; exit 0 ;;
    *)                 usage >&2; die "unknown option: $1" ;;
  esac
done

[[ "$instance" =~ ^[0-9]+$ ]] || die "--instance must be a non-negative integer"
[[ "$swarm" =~ ^[0-9]+$ ]] && (( swarm >= 1 && swarm <= 100 )) || die "--swarm must be 1..100"
[[ "$spacing" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "--spacing must be a number of metres"
if [[ $udp_out_set -eq 0 ]]; then
  if (( swarm > 1 )); then udp_out=127.0.0.1:14550; else udp_out="127.0.0.1:$((14550 + 10 * instance))"; fi
fi
[[ "$udp_out" == off || "$udp_out" == none ]] && udp_out=
[[ -n "$tcp_port" ]] || tcp_port=$((5760 + 10 * instance))
[[ "$tcp_port" =~ ^[0-9]+$ ]] && (( tcp_port >= 1024 && tcp_port <= 65535 )) || die "--tcp-port must be 1024..65535"
(( tcp_port + 10 * (swarm - 1) <= 65535 )) || die "--tcp-port $tcp_port leaves no room for $swarm vehicles 10 ports apart"

# GCS TCP port of instance $1. SITL takes a tcp: number of 1024 or more as the port itself
# (smaller ones are offsets from 5760 + 10*instance).
tcp_port_for() { echo $((tcp_port + 10 * ($1 - instance))); }

dir="$root/$vehicle"            # what comes with the program
data_dir="$data/$vehicle"       # what is written: the same folder, unless SITL_DATA is set
mkdir -p "$data_dir"
defaults="$dir/$vehicle.parm"
# SITL takes a comma-separated list of defaults files; nolog.parm sets LOG_BACKEND_TYPE 0.
[[ $log -eq 1 ]] || defaults+=",$root/nolog.parm"

download() {
  local plat="$1" url
  url="https://firmware.ardupilot.org/$fw_dir/stable/$plat"
  echo "Downloading $url/$bin_name ..."
  if command -v curl >/dev/null; then
    fetch() { curl -fL --progress-bar -o "$2" "$1"; }
  elif command -v wget >/dev/null; then
    fetch() { wget -q --show-progress -O "$2" "$1"; }
  else
    echo "need curl or wget to download the SITL binary" >&2; return 1
  fi
  fetch "$url/$bin_name" "$bin.tmp" || { rm -f "$bin.tmp"; return 1; }
  fetch "$url/git-version.txt" "$data_dir/git-linux.txt" 2>/dev/null || rm -f "$data_dir/git-linux.txt"
  chmod +x "$bin.tmp"
  mv "$bin.tmp" "$bin"
}

# Build from source at the same commit as the bundled Windows binaries
# (for platforms with no official prebuilt, e.g. 64-bit Raspberry Pi OS and macOS).
build_from_source() {
  local src="$data/.build/ardupilot" commit jobs mem_gb
  commit="$(awk '/^commit /{print $2; exit}' "$dir/git.txt")"
  for t in git python3 g++ make; do
    command -v "$t" >/dev/null || die "building needs '$t' (sudo apt install git python3 python3-venv g++ make;
  on macOS: xcode-select --install)"
  done
  echo "Building $bin_name for $(uname -sm) from ArduPilot source at ${commit:0:10}."
  echo "This is a one-time step: a few minutes on a PC or Mac, 30-60 or more on a Raspberry Pi."
  if [[ ! -d "$src/.git" ]]; then
    mkdir -p "$src"
    git -C "$src" init -q
    git -C "$src" remote add origin https://github.com/ArduPilot/ardupilot
  fi
  if [[ "$(git -C "$src" rev-parse -q --verify HEAD 2>/dev/null)" != "$commit" ]]; then
    git -C "$src" fetch --depth 1 origin "$commit"
    git -C "$src" checkout -q --force FETCH_HEAD
  fi
  git -C "$src" submodule update --init --recursive --depth 1
  if [[ ! -x "$src/.venv/bin/python" ]]; then
    python3 -m venv "$src/.venv" || die "python3 -m venv failed (sudo apt install python3-venv)"
    "$src/.venv/bin/pip" install -q --upgrade pip setuptools wheel
    "$src/.venv/bin/pip" install -q empy==3.3.4 pexpect future lxml dronecan
  fi
  # ~1 GB RAM per compile job; keep low-memory Pis from swapping to death.
  jobs=$(getconf _NPROCESSORS_ONLN)
  if [[ -r /proc/meminfo ]]; then mem_gb=$(( $(awk '/MemTotal/{print $2}' /proc/meminfo) / 1024 / 1024 ))
  else mem_gb=$(( $(sysctl -n hw.memsize) / 1024 / 1024 / 1024 )); fi
  (( mem_gb >= 1 && mem_gb < jobs )) && jobs=$mem_gb
  (( jobs < 1 )) && jobs=1
  (
    cd "$src"
    export PATH="$src/.venv/bin:$PATH"
    python waf configure --board sitl
    python waf "$vehicle" -j "$jobs"
  ) || die "build failed (source in $src; rerun to resume)"
  cp "$src/build/sitl/bin/$bin_name" "$bin.tmp"
  chmod +x "$bin.tmp"
  mv "$bin.tmp" "$bin"
  { echo "built from source"; cat "$dir/git.txt"; } > "$data_dir/git-linux.txt"
}

# Get a SITL binary if we don't have one yet: the installed app comes with them.
if [[ -z "$bin" ]]; then
  bin="$data_dir/$bin_name"
  [[ -x "$bin" || ! -x "$dir/$bin_name" || $update -eq 1 || $build -eq 1 ]] || bin="$dir/$bin_name"
  if [[ $update -eq 1 || $build -eq 1 || ! -x "$bin" ]]; then
    case "$(uname -s) $(uname -m)" in
      Linux\ x86_64|Linux\ amd64)  plats=(SITL_x86_64_linux_gnu) ;;
      Linux\ armv7l|Linux\ armv6l) plats=(SITL_arm_linux_gnueabihf) ;;
      # macOS has no official build either.
      # 64-bit ARM (e.g. Raspberry Pi 5): no official build, and the armhf one
      # needs 32-bit libs and breaks on 16K-page kernels, so build from source.
      *)             plats=() ;;
    esac
    ok=0
    if [[ $build -eq 0 ]]; then
      for p in ${plats[@]+"${plats[@]}"}; do download "$p" && { ok=1; break; }; done
    fi
    [[ $ok -eq 1 ]] || build_from_source
  fi
fi
[[ -x "$bin" ]] || die "SITL binary not found or not executable: $bin"
[[ $fetch_only -eq 0 ]] || { echo "Ready: $bin"; exit 0; }

# The binary only knows the locations.txt baked into it, so resolve names
# from our own copy (like sim_vehicle.py does) and pass coordinates.
if [[ "$location" != *,* ]]; then
  resolved="$(awk -F= -v name="$location" '
    { key = $1; gsub(/^[ \t]+|[ \t]+$/, "", key) }
    key == name { sub(/^[^=]*=/, ""); gsub(/^[ \t]+|[ \t\r]+$/, ""); print; exit }
  ' "$root/autotest/locations.txt")"
  [[ -n "$resolved" ]] || die "location '$location' not found in autotest/locations.txt"
  location="$resolved"
fi

# Home of swarm member $1: $1*spacing metres ahead of --home, along its heading.
swarm_home() {
  [[ $1 -eq 0 ]] && { echo "$location"; return; }
  awk -v loc="$location" -v d="$1" -v sp="$spacing" 'BEGIN {
    n = split(loc, p, ","); alt = (n > 2) ? p[3] : 0; hdg = (n > 3) ? p[4] : 0
    pi = atan2(0, -1); h = hdg * pi / 180; d *= sp
    lat = p[1] + d * cos(h) / 111319.5
    lon = p[2] + d * sin(h) / (111319.5 * cos(p[1] * pi / 180))
    printf "%.7f,%.7f,%s,%s\n", lat, lon, alt, hdg
  }'
}

# Sets args=() for instance $1 at home $2, with MAVLink sysid $3 (0 = leave as is).
sitl_args() {
  local serial0
  serial0="tcp:$(tcp_port_for "$1")"
  [[ $wait_gcs -eq 1 ]] && serial0+=:wait
  args=(-M "$model" -O "$2" -s "$speedup" -I "$1" --defaults "$defaults" --serial0 "$serial0")
  [[ $3 -ne 0 ]] && args+=(--sysid "$3")
  [[ $wipe -eq 1 ]] && args+=(-w)
  [[ -n "$udp_out" ]] && args+=(--serial1 "udpclient:$udp_out")
  args+=(${extra[@]+"${extra[@]}"})
}

# eeprom.bin, logs and terrain land in the working directory, so keep one per instance.
run_dir_for() { run_dir="$data_dir/run$1"; mkdir -p "$run_dir"; }

if (( swarm == 1 )); then
  sitl_args "$instance" "$location" 0
  run_dir_for "$instance"
  tcp=$(tcp_port_for "$instance")
  printf '\033[36mArduPilot SITL: %s (model %s), instance %s\033[0m\n' "$vehicle" "$model" "$instance"
  echo "  Home        : $location"
  echo "  MAVLink TCP : 127.0.0.1:$tcp (SERIAL0)"
  [[ -n "$udp_out" ]] && echo "  MAVLink UDP : sending to $udp_out (SERIAL1)"
  echo "  Run dir     : $run_dir"
  echo "  Binary      : $bin"
  if [[ $log -eq 1 ]]; then echo "  Logging     : on ($run_dir/logs)"; else echo "  Logging     : off (--log to enable)"; fi
  echo "  Ctrl+C to stop"
  echo
  cd "$run_dir"
  exec "$bin" "${args[@]}"
fi

# Swarm: start every vehicle in the background, logging to its run dir.
pids=()
insts=()
stop_all() {
  trap - INT TERM EXIT
  for pid in ${pids[@]+"${pids[@]}"}; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap 'stop_all; exit 130' INT TERM
trap stop_all EXIT

printf '\033[36mArduPilot SITL swarm: %s x %s (model %s), %s m apart along home heading\033[0m\n' \
  "$swarm" "$vehicle" "$model" "$spacing"
[[ -n "$udp_out" ]] && echo "  MAVLink UDP : all vehicles sending to $udp_out (SERIAL1)"
if [[ $log -eq 1 ]]; then echo "  Logging     : on ($vehicle/runN/logs)"; else echo "  Logging     : off (--log to enable)"; fi
echo
printf '  %-4s %-6s %-16s %s\n' inst sysid TCP home
for (( k = 0; k < swarm; k++ )); do
  inst=$((instance + k))
  home="$(swarm_home "$k")"
  sitl_args "$inst" "$home" $((inst + 1))
  run_dir_for "$inst"
  ( cd "$run_dir" && exec "$bin" "${args[@]}" ) > "$run_dir/sitl.log" 2>&1 < /dev/null &
  pids+=($!)
  insts+=("$inst")
  printf '  %-4s %-6s %-16s %s\n' "$inst" $((inst + 1)) "127.0.0.1:$(tcp_port_for "$inst")" "$home"
done
echo
echo "  Logs: $vehicle/runN/sitl.log   Ctrl+C to stop all"
echo

reported=()
while :; do
  sleep 1
  alive=0
  for i in "${!pids[@]}"; do
    if kill -0 "${pids[$i]}" 2>/dev/null; then
      alive=$((alive + 1))
    elif [[ -z "${reported[$i]:-}" ]]; then
      reported[$i]=1
      printf '\033[33m  instance %s exited; see %s\033[0m\n' "${insts[$i]}" "$data_dir/run${insts[$i]}/sitl.log"
    fi
  done
  (( alive > 0 )) || break
done
