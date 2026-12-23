param(
  [string]$Port = "COM20",
  [string]$SifliSdk = $env:SIFLI_SDK,
  [string]$BuildDir = "",
  [string]$LogPath = "",
  # 板名决定默认 BuildDir(build_<board>_hcpu);显式 -BuildDir 时忽略
  [string]$Board = "sf32lb52-micband-v1"
)

$ErrorActionPreference = "Stop"

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$firmwareDir = Resolve-Path -LiteralPath (Join-Path $scriptDir "..")

if (-not $SifliSdk) {
  throw "SIFLI_SDK is not set. Pass -SifliSdk or run the SiFli SDK export script first."
}

$sdkRoot = Resolve-Path -LiteralPath $SifliSdk
$downloader = Join-Path $sdkRoot "tools\uart_download\ImgDownUart.exe"
if (-not (Test-Path -LiteralPath $downloader)) {
  throw "Verified UART downloader not found: $downloader"
}

if (-not $BuildDir) {
  $BuildDir = Join-Path $firmwareDir ("project\build_" + $Board + "_hcpu")
}
$resolvedBuildDir = Resolve-Path -LiteralPath $BuildDir

$requiredFiles = @(
  "ImgBurnList.ini",
  "bootloader\bootloader.bin",
  "main.bin",
  "ftab\ftab.bin"
)

foreach ($file in $requiredFiles) {
  $path = Join-Path $resolvedBuildDir $file
  if (-not (Test-Path -LiteralPath $path)) {
    throw "Missing flash input: $path. Build DayoTag firmware before flashing."
  }
}

if ($Port -match '^\d+$') {
  $Port = "COM$Port"
}
$Port = $Port.ToUpperInvariant()

if (-not $LogPath) {
  $safePort = $Port.ToLowerInvariant()
  $LogPath = Join-Path $resolvedBuildDir "ImgBurn-$safePort-ziyan.log"
}

$resolvedLogPath = [System.IO.Path]::GetFullPath($LogPath)
if (Test-Path -LiteralPath $resolvedLogPath) {
  Remove-Item -LiteralPath $resolvedLogPath -Force
}

Push-Location $resolvedBuildDir
try {
  Write-Host "Flashing DayoTag firmware on $Port with ImgDownUart..."
  & $downloader `
    --func 0 `
    --port $Port `
    --baund 1000000 `
    --loadram 1 `
    --postact 1 `
    --compare `
    --verify `
    --device SF32LB52X_NOR `
    --file ImgBurnList.ini `
    --log $resolvedLogPath

  $exitCode = $LASTEXITCODE
} finally {
  Pop-Location
}

if ($exitCode -ne 0) {
  throw "ImgDownUart exited with code $exitCode. See log: $resolvedLogPath"
}

if (-not (Test-Path -LiteralPath $resolvedLogPath)) {
  throw "ImgDownUart did not write a log file: $resolvedLogPath"
}

$logText = Get-Content -LiteralPath $resolvedLogPath -Raw
if ($logText -notmatch "FINAL_PASS") {
  $tail = (Get-Content -LiteralPath $resolvedLogPath -Tail 40) -join "`n"
  throw "Flash did not reach FINAL_PASS. Log tail:`n$tail"
}

Write-Host "DayoTag flash FINAL_PASS: $resolvedLogPath"
