param(
    [string]$Version = $env:DIALTONE_ROBOT_VERSION,
    [string]$InstallDir = $(if ($env:DIALTONE_ROBOT_INSTALL_DIR) { $env:DIALTONE_ROBOT_INSTALL_DIR } else { Join-Path $HOME ".local\bin" })
)
$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"
$repo = if ($env:DIALTONE_ROBOT_REPO) { $env:DIALTONE_ROBOT_REPO } else { "timcash/dialtone-robot" }
$asset = "dialtone-robot-windows-amd64.exe"
$base = if ($Version) { "https://github.com/$repo/releases/download/$Version" } else { "https://github.com/$repo/releases/latest/download" }
$tmp = Join-Path ([System.IO.Path]::GetTempPath()) ("dialtone-robot-" + [Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $tmp | Out-Null
try {
    $bin = Join-Path $tmp $asset
    $sumFile = Join-Path $tmp "$asset.sha256"
    Invoke-WebRequest -UseBasicParsing -Uri "$base/$asset" -OutFile $bin
    Invoke-WebRequest -UseBasicParsing -Uri "$base/$asset.sha256" -OutFile $sumFile
    $expected = ((Get-Content $sumFile -Raw).Trim() -split '\s+')[0].ToLowerInvariant()
    $actual = (Get-FileHash -Algorithm SHA256 $bin).Hash.ToLowerInvariant()
    if ($expected -ne $actual) { throw "SHA-256 mismatch: expected $expected got $actual" }
    New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null
    $dest = Join-Path $InstallDir "dialtone-robot.exe"
    Move-Item -Force $bin $dest
    Write-Output "installed $dest"
} finally {
    Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
}
