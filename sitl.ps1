<#
.SYNOPSIS
  Launch ArduPilot SITL (prebuilt Windows binaries) for copter or plane.
  On Linux use ./sitl.sh instead (same options, GNU-style: --home, --speedup, ...).

.EXAMPLE
  .\sitl.ps1                    # no arguments: open the GUI (sitl_gui.py)
  .\sitl.ps1 -Speedup 2         # options without a vehicle: a plane
  .\sitl.ps1 copter
  .\sitl.ps1 plane -Speedup 5
  .\sitl.ps1 copter -Instance 1 -Wipe
  .\sitl.ps1 copter -Log
  .\sitl.ps1 copter -Model hexa -Home "37.4133,-121.9967,10,0"
  .\sitl.ps1 plane -Home "Apollo XI"
  .\sitl.ps1 copter -Swarm 5
  .\sitl.ps1 plane -Swarm 3 -Home "Apollo XI" -Spacing 20
#>
param(
  # copter or plane (the default). With no arguments at all, the GUI opens instead.
  [Parameter(Position = 0)]
  [ValidateSet('copter', 'plane')]
  [string]$Vehicle,

  # SITL physics model; defaults to 'quad' for copter, 'plane' for plane.
  [string]$Model,

  # lat,lon,alt(m AMSL),heading, or a name from autotest\locations.txt (e.g. CMAC).
  # Default is the Apollo XI field, facing along its runway.
  [Alias('Home')]
  [string]$Location = 'Apollo XI',

  [double]$Speedup = 1,

  # Each instance shifts all ports by 10*N and gets its own eeprom/logs.
  [int]$Instance = 0,

  # Launch N vehicles (instances Instance..Instance+N-1, MAVLink sysid = instance+1),
  # lined up ahead of -Home along its heading, -Spacing metres apart.
  [ValidateRange(1, 100)]
  [int]$Swarm = 1,

  [double]$Spacing = 10,

  # Reset parameters/eeprom to defaults.
  [switch]$Wipe,

  # Write dataflash logs (.BIN) to <vehicle>\runN\logs. Off by default: they grow by tens of MB per flight.
  [switch]$Log,

  # Extra UDP stream for GCS apps that listen on 14550. Default: 127.0.0.1:14550+10*Instance,
  # or 127.0.0.1:14550 for every vehicle of a swarm (one GCS sees all). '' or off to disable.
  [string]$UdpOut,

  # GCS TCP port (SERIAL0) of the first vehicle; each further swarm vehicle gets the next +10.
  # Default: 5760 + 10*Instance.
  [ValidateRange(1024, 65535)]
  [int]$TcpPort,

  # Hold the sim at boot until a GCS connects to the TCP port (SITL's stock behavior).
  [switch]$WaitForGcs,

  # Extra args passed straight to the SITL binary.
  [string[]]$ExtraArgs = @()
)

$ErrorActionPreference = 'Stop'
$inv = [cultureinfo]::InvariantCulture

# No arguments: open the GUI (sitl_gui.py) in its own window and return, after installing
# what it needs: Python 3.8+ with tkinter, Pillow for faster satellite map tiles, and numpy,
# moderngl and PyAV for its camera. (sitl.sh does the same on Linux.)
function Invoke-Py($py, [string[]]$PyArgs) {
  # Exit code of a Python run; output shown only with -Verbose. Never throws on stderr.
  $ErrorActionPreference = 'Continue'
  $pre = @(if ($py.Name -eq 'py.exe') { '-3' })
  & $py.Source @pre @PyArgs 2>&1 | Write-Verbose
  $LASTEXITCODE
}

function Test-PyModule($py, [string]$module) {
  (Invoke-Py $py '-c', "import importlib.util as u, sys; sys.exit(u.find_spec('$module') is None)") -eq 0
}

function Find-Python {
  # The py launcher first, then python, then per-user installs not on PATH yet;
  # never the Microsoft Store placeholders in WindowsApps.
  $candidates = @('py', 'python') + @(Get-ChildItem "$env:LOCALAPPDATA\Programs\Python\Launcher\py.exe",
    "$env:LOCALAPPDATA\Programs\Python\Python3*\python.exe" -ErrorAction SilentlyContinue |
    Sort-Object FullName -Descending | ForEach-Object FullName)
  foreach ($c in $candidates) {
    $cmd = Get-Command $c -CommandType Application -ErrorAction SilentlyContinue |
      Where-Object { $_.Source -notmatch '\\WindowsApps\\' } | Select-Object -First 1
    if ($cmd -and (Invoke-Py $cmd '-c', 'import sys; sys.exit(sys.version_info < (3, 8))') -eq 0) { return $cmd }
  }
}

if (-not $Vehicle -and $PSBoundParameters.Count) { $Vehicle = 'plane' }   # options but no vehicle

if (-not $Vehicle) {
  $py = Find-Python
  if (-not $py) {
    if (-not (Get-Command winget -ErrorAction SilentlyContinue)) {
      throw 'The GUI needs Python 3.8+: install it from https://www.python.org/downloads/ and run this again.'
    }
    Write-Host 'Installing Python 3 for the GUI (one-time, with winget) ...' -ForegroundColor Cyan
    $wingetArgs = 'install', '--exact', '--id', 'Python.Python.3.13', '--silent',
      '--accept-package-agreements', '--accept-source-agreements', '--disable-interactivity'
    winget @wingetArgs --scope user        # no admin rights needed
    if ($LASTEXITCODE) { winget @wingetArgs }
    # winget puts Python on PATH for new shells only.
    $env:Path = [Environment]::GetEnvironmentVariable('Path', 'User') + ';' + [Environment]::GetEnvironmentVariable('Path', 'Machine')
    $py = Find-Python
    if (-not $py) { throw 'Installing Python failed: install it from https://www.python.org/downloads/ and run this again.' }
  }
  if (-not (Test-PyModule $py 'tkinter')) {
    throw "$($py.Source) has no tkinter: rerun its installer, choose Modify and tick 'tcl/tk and IDLE'."
  }
  if (-not (Test-PyModule $py 'PIL')) {
    Write-Host 'Installing Pillow for faster satellite map tiles (one-time) ...' -ForegroundColor Cyan
    if (Invoke-Py $py '-m', 'pip', 'install', '--user', '--quiet', '--disable-pip-version-check', 'pillow') {
      Write-Host '  Pillow did not install; the GUI works without it, satellite tiles just load slower.' -ForegroundColor Yellow
    }
  }
  # The GUI's camera (sitl_video.py: video over RTSP) also needs numpy, moderngl and PyAV.
  $missing = @('numpy', 'moderngl', 'av' | Where-Object { -not (Test-PyModule $py $_) })
  if ($missing) {
    Write-Host "Installing $($missing -join ', ') for the GUI's camera (one-time) ..." -ForegroundColor Cyan
    if (Invoke-Py $py (@('-m', 'pip', 'install', '--user', '--quiet', '--disable-pip-version-check') + $missing)) {
      Write-Host "  They did not install; the GUI works without them, only its camera won't start." -ForegroundColor Yellow
    }
  }
  # pyw.exe / pythonw.exe run the GUI without a console window.
  $pyw = Join-Path (Split-Path $py.Source) ($py.Name -replace '\.exe$', 'w.exe')
  if (-not (Test-Path $pyw)) { $pyw = $py.Source }
  $pre = @(if ($py.Name -eq 'py.exe') { '-3' })
  Start-Process -FilePath $pyw -ArgumentList ($pre + ('"' + (Join-Path $PSScriptRoot 'sitl_gui.py') + '"')) -WorkingDirectory $PSScriptRoot
  Write-Host 'Opened the SITL GUI.'
  return
}
$dir = Join-Path $PSScriptRoot $Vehicle
$exe = Join-Path $dir $(if ($Vehicle -eq 'copter') { 'ArduCopter.exe' } else { 'ArduPlane.exe' })
$defaults = Join-Path $dir "$Vehicle.parm"
# SITL takes a comma-separated list of defaults files; nolog.parm sets LOG_BACKEND_TYPE 0.
if (-not $Log) { $defaults += ',' + (Join-Path $PSScriptRoot 'nolog.parm') }
if (-not $Model) { $Model = if ($Vehicle -eq 'copter') { 'quad' } else { 'plane' } }
if (-not $PSBoundParameters.ContainsKey('UdpOut')) {
  $UdpOut = if ($Swarm -gt 1) { '127.0.0.1:14550' } else { "127.0.0.1:$(14550 + 10 * $Instance)" }
}
if ($UdpOut -in 'off', 'none') { $UdpOut = '' }
if (-not $TcpPort) { $TcpPort = 5760 + 10 * $Instance }
if ($TcpPort + 10 * ($Swarm - 1) -gt 65535) { throw "-TcpPort $TcpPort leaves no room for $Swarm vehicles 10 ports apart" }

# GCS TCP port of instance $inst. SITL takes a tcp: number of 1024 or more as the port itself
# (smaller ones are offsets from 5760 + 10*instance).
function Get-TcpPort([int]$inst) { $TcpPort + 10 * ($inst - $Instance) }

# The binary only knows the locations.txt baked into its ROMFS, so resolve names
# from our own copy (like sim_vehicle.py does) and pass coordinates.
if ($Location -notmatch ',') {
  $line = Get-Content (Join-Path $PSScriptRoot 'autotest\locations.txt') |
    Where-Object { $_ -match "^\s*$([regex]::Escape($Location))\s*=" } | Select-Object -First 1
  if (-not $line) { throw "Location '$Location' not found in autotest\locations.txt" }
  $Location = ($line -split '=', 2)[1].Trim()
}

# Home of swarm member $k: $k*Spacing metres ahead of -Home, along its heading.
function Get-SwarmHome([int]$k) {
  if ($k -eq 0) { return $Location }
  $p = $Location -split ','
  $lat = [double]::Parse($p[0], $inv); $lon = [double]::Parse($p[1], $inv)
  $alt = if ($p.Count -gt 2) { $p[2] } else { '0' }
  $hdg = if ($p.Count -gt 3) { $p[3] } else { '0' }
  $h = [double]::Parse($hdg, $inv) * [math]::PI / 180
  $d = $k * $Spacing
  $lat2 = $lat + $d * [math]::Cos($h) / 111319.5
  $lon2 = $lon + $d * [math]::Sin($h) / (111319.5 * [math]::Cos($lat * [math]::PI / 180))
  [string]::Format($inv, '{0:F7},{1:F7},{2},{3}', $lat2, $lon2, $alt, $hdg)
}

function Get-SitlArgs([int]$inst, [string]$loc, [int]$sysid) {
  $a = @('-M', $Model, '-O', $loc, '-s', $Speedup.ToString($inv), '-I', $inst, '--defaults', $defaults,
    '--serial0', "tcp:$(Get-TcpPort $inst)$(if ($WaitForGcs) { ':wait' })")
  if ($sysid) { $a += @('--sysid', $sysid) }
  if ($Wipe) { $a += '-w' }
  if ($UdpOut) { $a += @('--serial1', "udpclient:$UdpOut") }
  $a + $ExtraArgs
}

function New-RunDir([int]$inst) {
  # eeprom.bin, logs and terrain land in the working directory, so keep one per instance.
  $d = Join-Path $dir "run$inst"
  New-Item -ItemType Directory -Force $d | Out-Null
  $d
}

if ($Swarm -eq 1) {
  $runDir = New-RunDir $Instance
  $tcp = Get-TcpPort $Instance
  Write-Host "ArduPilot SITL: $Vehicle (model $Model), instance $Instance" -ForegroundColor Cyan
  Write-Host "  Home        : $Location"
  Write-Host "  MAVLink TCP : 127.0.0.1:$tcp (SERIAL0)"
  if ($UdpOut) { Write-Host "  MAVLink UDP : sending to $UdpOut (SERIAL1)" }
  Write-Host "  Run dir     : $runDir"
  Write-Host "  Logging     : $(if ($Log) { "on ($runDir\logs)" } else { 'off (-Log to enable)' })"
  Write-Host "  Ctrl+C to stop`n"

  $sitlArgs = Get-SitlArgs $Instance $Location 0
  Push-Location $runDir
  try { & $exe @sitlArgs } finally { Pop-Location }
  return
}

# Swarm: start every vehicle in the background, logging to its run dir.
function Format-Arg([string]$s) { if ($s -match '[\s"]' -or $s -eq '') { '"' + ($s -replace '"', '\"') + '"' } else { $s } }

Write-Host "ArduPilot SITL swarm: $Swarm x $Vehicle (model $Model), $Spacing m apart along home heading" -ForegroundColor Cyan
if ($UdpOut) { Write-Host "  MAVLink UDP : all vehicles sending to $UdpOut (SERIAL1)" }
Write-Host "  Logging     : $(if ($Log) { "on ($Vehicle\runN\logs)" } else { 'off (-Log to enable)' })"
Write-Host ''
Write-Host ('  {0,-4} {1,-6} {2,-16} {3}' -f 'inst', 'sysid', 'TCP', 'home')
$procs = @()
try {
  for ($k = 0; $k -lt $Swarm; $k++) {
    $inst = $Instance + $k
    $loc = Get-SwarmHome $k
    $runDir = New-RunDir $inst
    $argLine = (Get-SitlArgs $inst $loc ($inst + 1) | ForEach-Object { Format-Arg "$_" }) -join ' '
    $p = Start-Process -FilePath $exe -ArgumentList $argLine -WorkingDirectory $runDir -NoNewWindow -PassThru `
      -RedirectStandardOutput (Join-Path $runDir 'sitl.log') -RedirectStandardError (Join-Path $runDir 'sitl.err.log')
    $null = $p.Handle   # hold a handle, or ExitCode reads empty once the process has exited
    $procs += [pscustomobject]@{ Instance = $inst; Process = $p; Reported = $false }
    Write-Host ('  {0,-4} {1,-6} {2,-16} {3}' -f $inst, ($inst + 1), "127.0.0.1:$(Get-TcpPort $inst)", $loc)
  }
  Write-Host "`n  Logs: $Vehicle\runN\sitl.log   Ctrl+C to stop all`n"

  while ($true) {
    Start-Sleep -Seconds 1
    $alive = 0
    foreach ($e in $procs) {
      if (-not $e.Process.HasExited) { $alive++ }
      elseif (-not $e.Reported) {
        $e.Reported = $true
        Write-Host "  instance $($e.Instance) exited (code $($e.Process.ExitCode)); see $Vehicle\run$($e.Instance)\sitl.log" -ForegroundColor Yellow
      }
    }
    if ($alive -eq 0) { break }
  }
} finally {
  foreach ($e in $procs) { if (-not $e.Process.HasExited) { Stop-Process -Id $e.Process.Id -Force -ErrorAction SilentlyContinue } }
}
