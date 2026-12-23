param(
  [string]$SifliSdk = $env:SIFLI_SDK,
  # 可装 v1/v2 任一板(或逗号分隔装多个);两板并存互不影响
  [string]$Board = "sf32lb52-micband-v1"
)

$ErrorActionPreference = "Stop"

$boardName = $Board
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$source = Resolve-Path -LiteralPath (Join-Path $scriptDir "..\boards\$boardName")
$thirdPartySource = Resolve-Path -LiteralPath (Join-Path $scriptDir "..\third_party\sifli_external")

function Test-IsUnderPath {
  param(
    [Parameter(Mandatory = $true)][string]$Path,
    [Parameter(Mandatory = $true)][string]$Root
  )

  $fullPath = [System.IO.Path]::GetFullPath($Path)
  $fullRoot = [System.IO.Path]::GetFullPath($Root).TrimEnd('\', '/') + [System.IO.Path]::DirectorySeparatorChar
  return $fullPath.StartsWith($fullRoot, [System.StringComparison]::OrdinalIgnoreCase)
}

function Replace-Directory {
  param(
    [Parameter(Mandatory = $true)][string]$Source,
    [Parameter(Mandatory = $true)][string]$Target,
    [Parameter(Mandatory = $true)][string]$AllowedRoot
  )

  if (Test-Path -LiteralPath $Target) {
    $resolvedTarget = (Resolve-Path -LiteralPath $Target).Path
    if (-not (Test-IsUnderPath -Path $resolvedTarget -Root $AllowedRoot)) {
      throw "Refusing to replace unexpected path: $resolvedTarget"
    }
    Remove-Item -LiteralPath $resolvedTarget -Recurse -Force
  }

  Copy-Item -LiteralPath $Source -Destination $Target -Recurse
}

function Write-Utf8NoBom {
  param(
    [Parameter(Mandatory = $true)][string]$Path,
    [Parameter(Mandatory = $true)][string]$Content
  )

  $encoding = New-Object System.Text.UTF8Encoding $false
  [System.IO.File]::WriteAllText($Path, $Content, $encoding)
}

function Test-FileHasUtf8Bom {
  param([Parameter(Mandatory = $true)][string]$Path)

  if (-not (Test-Path -LiteralPath $Path)) {
    return $false
  }

  $bytes = [System.IO.File]::ReadAllBytes($Path)
  return $bytes.Length -ge 3 -and $bytes[0] -eq 0xEF -and $bytes[1] -eq 0xBB -and $bytes[2] -eq 0xBF
}

function Ensure-ExternalSConscript {
  param([Parameter(Mandatory = $true)][string]$ExternalDir)

  $sconscriptPath = Join-Path $ExternalDir "SConscript"
  if (Test-Path -LiteralPath $sconscriptPath) {
    $content = Get-Content -LiteralPath $sconscriptPath -Raw
    if (Test-FileHasUtf8Bom -Path $sconscriptPath) {
      Write-Utf8NoBom -Path $sconscriptPath -Content $content
    }
    return
  }

  $content = @'
import os
from building import *

objs = []
cwd = GetCurrentDir()

for item in os.listdir(cwd):
    path = os.path.join(cwd, item)
    if os.path.isfile(os.path.join(path, 'SConscript')):
        objs = objs + SConscript(os.path.join(item, 'SConscript'))

Return('objs')
'@

  Write-Utf8NoBom -Path $sconscriptPath -Content ($content + "`r`n")
}

function Ensure-ExternalKconfigSources {
  param([Parameter(Mandatory = $true)][string]$ExternalDir)

  $kconfigPath = Join-Path $ExternalDir "Kconfig"
  if (Test-Path -LiteralPath $kconfigPath) {
    $content = Get-Content -LiteralPath $kconfigPath -Raw
  } else {
    $content = "menu `"External Components`"`r`nendmenu`r`n"
  }
  $hadBom = Test-FileHasUtf8Bom -Path $kconfigPath

  $requiredSources = @(
    'source "$SIFLI_SDK/external/FlashDB/Kconfig"'
  )

  $missing = @()
  foreach ($line in $requiredSources) {
    if ($content -notmatch [regex]::Escape($line)) {
      $missing += $line
    }
  }

  if ($missing.Count -eq 0 -and -not $hadBom) {
    return
  }

  $insert = ($missing -join "`r`n") + "`r`n"
  $endMenu = $content.LastIndexOf("endmenu", [System.StringComparison]::OrdinalIgnoreCase)
  if ($endMenu -lt 0) {
    $content = "menu `"External Components`"`r`n" + $content.TrimEnd() + "`r`n" + $insert + "endmenu`r`n"
  } else {
    $content = $content.Substring(0, $endMenu) + $insert + $content.Substring($endMenu)
  }

  Write-Utf8NoBom -Path $kconfigPath -Content $content
}

if (-not $SifliSdk) {
  throw "SIFLI_SDK is not set. Pass -SifliSdk or run the SiFli SDK export script first."
}

$sdkRoot = Resolve-Path -LiteralPath $SifliSdk
$boardsDir = Join-Path $sdkRoot "customer\boards"
$target = Join-Path $boardsDir $boardName
$externalDir = Join-Path $sdkRoot "external"

if (-not (Test-Path -LiteralPath $boardsDir)) {
  throw "SiFli board directory not found: $boardsDir"
}

if (-not (Test-Path -LiteralPath $externalDir)) {
  throw "SiFli external directory not found: $externalDir"
}

$resolvedBoardsDir = (Resolve-Path -LiteralPath $boardsDir).Path
$resolvedExternalDir = (Resolve-Path -LiteralPath $externalDir).Path

Replace-Directory -Source $source.Path -Target $target -AllowedRoot $resolvedBoardsDir
Write-Host "Installed $boardName to $target"

foreach ($packageName in @("FlashDB")) {
  $packageSource = Join-Path $thirdPartySource.Path $packageName
  if (-not (Test-Path -LiteralPath $packageSource)) {
    throw "Missing bundled external package: $packageSource"
  }

  $packageTarget = Join-Path $externalDir $packageName
  Replace-Directory -Source $packageSource -Target $packageTarget -AllowedRoot $resolvedExternalDir
  Write-Host "Installed external package $packageName to $packageTarget"
}

Ensure-ExternalSConscript -ExternalDir $externalDir
Ensure-ExternalKconfigSources -ExternalDir $externalDir
Write-Host "Updated SiFli external build metadata"
