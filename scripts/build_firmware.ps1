#!/usr/bin/env pwsh
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Log([string]$Message) {
    [Console]::Error.WriteLine("[build-15.50] $Message")
}

function Fail([string]$Message) {
    [Console]::Error.WriteLine("[build-15.50] ERROR: $Message")
    exit 1
}

try {
    [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
} catch {
}

$ScriptDir = $PSScriptRoot
if (-not $ScriptDir) {
    $ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
}
$Root = Split-Path -Parent $ScriptDir
$Fw = Join-Path (Join-Path $Root 'firmware') 'ziyan'

$Action = ''
$DepsArg = ''
$JobsArg = ''
$i = 0
while ($i -lt $args.Count) {
    $arg = [string]$args[$i]
    switch -Regex ($arg) {
        '^--deps$' {
            $i++
            if ($i -ge $args.Count) { Fail '--deps requires a value' }
            $DepsArg = [string]$args[$i]
        }
        '^--deps=(.*)$' {
            $DepsArg = $Matches[1]
        }
        '^--jobs$' {
            $i++
            if ($i -ge $args.Count) { Fail '--jobs requires a value' }
            $JobsArg = [string]$args[$i]
        }
        '^--jobs=(.*)$' {
            $JobsArg = $Matches[1]
        }
        '^-' {
            Fail "unknown option: $arg"
        }
        default {
            if ($Action) { Fail "unexpected argument: $arg" }
            $Action = $arg
        }
    }
    $i++
}
if (-not $Action) { $Action = 'build' }

if ($DepsArg) {
    $Deps = $DepsArg
} elseif ($env:MICBAND_FW_DEPS) {
    $Deps = $env:MICBAND_FW_DEPS
} else {
    if ($env:LOCALAPPDATA) {
        $base = $env:LOCALAPPDATA
    } elseif ($env:USERPROFILE) {
        $base = Join-Path $env:USERPROFILE '.cache'
    } else {
        $base = Join-Path $HOME '.cache'
    }
    $Deps = Join-Path $base 'micband-firmware-15.50'
}
$Deps = [IO.Path]::GetFullPath($Deps)

$JobsText = $JobsArg
if (-not $JobsText) { $JobsText = $env:MICBAND_JOBS }
if (-not $JobsText) { $JobsText = '1' }
try {
    $Jobs = [int]$JobsText
} catch {
    Fail "--jobs must be a positive integer: $JobsText"
}
if ($Jobs -lt 1) { Fail "--jobs must be a positive integer: $JobsText" }

$Cache = Join-Path $Deps 'cache'
$ToolsRoot = Join-Path $Deps 'sifli-tools'
$UvDir = Join-Path $Deps 'uv'
$env:UV_CACHE_DIR = Join-Path $Deps 'uv-cache'
$env:UV_PYTHON_INSTALL_DIR = Join-Path $Deps 'uv-python'
$env:SIFLI_SDK_TOOLS_PATH = $ToolsRoot
if (-not $env:SOURCE_DATE_EPOCH) { $env:SOURCE_DATE_EPOCH = '1797990278' }
if (-not $env:SIFLI_SDK_MIRROR_CHINA) { $env:SIFLI_SDK_MIRROR_CHINA = '1' }
$env:TZ = 'UTC'
$env:PYTHONHASHSEED = '0'
$env:PYTHONUTF8 = '1'
$env:LC_ALL = 'C'

$SdkCommit = '72f76763bc4176b54d054b6acd84a558aa7ee7f3'
$BtCommit = '12858e151fbc6bb4dab7f6bdb8d951f2e3589340'
$SchemaCommit = '304658c6edd5497211b7d152932327ce6e4450ff'
$PwshExe = (Get-Process -Id $PID).Path
$script:UvExe = ''

Log 'platform: windows'

function Initialize-Dirs {
    New-Item -ItemType Directory -Force -Path $Deps, $Cache, $UvDir | Out-Null
}

function Ensure-Uv {
    $found = Get-Command uv -ErrorAction SilentlyContinue
    if ($found) {
        $script:UvExe = $found.Source
        return
    }
    Log "uv not found, downloading to $UvDir"
    $installer = Join-Path $Deps 'uv-install.ps1'
    Download-File 'https://astral.sh/uv/install.ps1' $installer
    $oldUnmanaged = $env:UV_UNMANAGED_INSTALL
    $env:UV_UNMANAGED_INSTALL = $UvDir
    try {
        & $PwshExe -NoProfile -ExecutionPolicy Bypass -File $installer
        if ($LASTEXITCODE -ne 0) { Fail 'uv installer failed' }
    } finally {
        if ($null -eq $oldUnmanaged) {
            Remove-Item Env:UV_UNMANAGED_INSTALL -ErrorAction SilentlyContinue
        } else {
            $env:UV_UNMANAGED_INSTALL = $oldUnmanaged
        }
    }
    $candidates = @(
        (Join-Path $UvDir 'uv.exe'),
        (Join-Path (Join-Path $UvDir 'bin') 'uv.exe')
    )
    foreach ($candidate in $candidates) {
        if (Test-Path -LiteralPath $candidate) {
            $script:UvExe = $candidate
            break
        }
    }
    if (-not $script:UvExe) {
        $found = Get-Command uv -ErrorAction SilentlyContinue
        if ($found) { $script:UvExe = $found.Source }
    }
    if (-not $script:UvExe) { Fail 'uv install failed' }
    $env:PATH = (Split-Path -Parent $script:UvExe) + ';' + $env:PATH
}

function Download-File([string]$Url, [string]$Out) {
    if ((Test-Path -LiteralPath $Out) -and ((Get-Item -LiteralPath $Out).Length -gt 0)) {
        return
    }
    Log "downloading $Url"
    $parent = Split-Path -Parent $Out
    New-Item -ItemType Directory -Force -Path $parent | Out-Null
    $part = "$Out.part"
    for ($attempt = 1; $attempt -le 3; $attempt++) {
        try {
            if (Test-Path -LiteralPath $part) { Remove-Item -Force -LiteralPath $part }
            if ($PSVersionTable.PSVersion.Major -ge 6) {
                Invoke-WebRequest -Uri $Url -OutFile $part
            } else {
                Invoke-WebRequest -UseBasicParsing -Uri $Url -OutFile $part
            }
            Move-Item -Force -LiteralPath $part -Destination $Out
            return
        } catch {
            if ($attempt -eq 3) { Fail "download failed: $Url ($($_.Exception.Message))" }
            Start-Sleep -Seconds 2
        }
    }
}

function Fetch-Tar([string]$Name, [string]$Url, [string]$Dest) {
    $archive = Join-Path $Cache "$Name.tar.gz"
    Download-File $Url $archive
    if (Test-Path -LiteralPath $Dest) { Remove-Item -Recurse -Force -LiteralPath $Dest }
    New-Item -ItemType Directory -Force -Path $Dest | Out-Null
    Log "extracting $Name"
    $tar = Get-Command tar -ErrorAction SilentlyContinue
    if (-not $tar) { Fail 'tar is required to extract downloaded archives' }
    & $tar.Source -xzf $archive --strip-components=1 -C $Dest
    if ($LASTEXITCODE -ne 0) { Fail "extract failed: $archive" }
}

function Apply-PatchFile([string]$SdkDir, [string]$PatchFile) {
    if (-not (Test-Path -LiteralPath $PatchFile)) { Fail "missing SDK patch: $PatchFile" }
    Log "applying SDK patch $(Split-Path -Leaf $PatchFile)"
    Push-Location -LiteralPath $SdkDir
    try {
        $git = Get-Command git -ErrorAction SilentlyContinue
        if ($git) {
            & git apply --check $PatchFile
            if ($LASTEXITCODE -ne 0) { Fail "git apply --check failed: $PatchFile" }
            & git apply $PatchFile
            if ($LASTEXITCODE -ne 0) { Fail "git apply failed: $PatchFile" }
            return
        }
        $patch = Get-Command patch -ErrorAction SilentlyContinue
        if (-not $patch) { Fail 'git or patch is required to apply SDK patches' }
        $patchText = Get-Content -Raw -LiteralPath $PatchFile
        $patchText | & patch -p1 --dry-run
        if ($LASTEXITCODE -ne 0) { Fail "patch --dry-run failed: $PatchFile" }
        $patchText | & patch -p1
        if ($LASTEXITCODE -ne 0) { Fail "patch failed: $PatchFile" }
    } finally {
        Pop-Location
    }
}

function Setup-Sdk([string]$Board, [string]$SdkDir, [string]$PatchFile) {
    $marker = Join-Path $SdkDir '.micband-ready-15.50'
    if (Test-Path -LiteralPath $marker) {
        Log "reusing prepared SDK: $SdkDir"
        return
    }
    Log "preparing SiFli SDK for $Board ($SdkCommit)"
    Fetch-Tar "SiFli-SDK-$SdkCommit" "https://github.com/OpenSiFli/SiFli-SDK/archive/$SdkCommit.tar.gz" $SdkDir
    $btDest = Join-Path (Join-Path $SdkDir 'middleware') 'bluetooth'
    Fetch-Tar "SiFli-Bluetooth-$BtCommit" "https://github.com/OpenSiFli/SiFli-Bluetooth/archive/$BtCommit.tar.gz" $btDest
    $schemaDest = Join-Path (Join-Path $SdkDir 'tools') 'SiliconSchema'
    Fetch-Tar "SiliconSchema-$SchemaCommit" "https://github.com/OpenSiFli/SiliconSchema/archive/$SchemaCommit.tar.gz" $schemaDest
    Apply-PatchFile $SdkDir $PatchFile
    Log 'installing board files and third-party libraries into SDK'
    $installer = Join-Path (Join-Path $Fw 'scripts') 'install_custom_board.py'
    & $script:UvExe run --python 3.13 --no-project python $installer --sdk $SdkDir --board $Board
    if ($LASTEXITCODE -ne 0) { Fail 'install_custom_board.py failed' }
    New-Item -ItemType File -Force -Path $marker | Out-Null
}

function Install-Env([string]$SdkDir) {
    $installPs1 = Join-Path $SdkDir 'install.ps1'
    for ($attempt = 1; $attempt -le 3; $attempt++) {
        Log "installing build environment (uv/Python 3.13/toolchain, attempt $attempt): $SdkDir"
        Push-Location -LiteralPath $SdkDir
        try {
            & $PwshExe -NoProfile -ExecutionPolicy Bypass -File $installPs1 --profile default
            $code = $LASTEXITCODE
        } finally {
            Pop-Location
        }
        if ($code -eq 0) { return }
        Start-Sleep -Seconds 5
    }
    Fail "build environment install failed: $SdkDir"
}

function Prepare-Source([string]$Work) {
    if (Test-Path -LiteralPath $Work) { Remove-Item -Recurse -Force -LiteralPath $Work }
    $fwParent = Join-Path $Work 'firmware'
    $workHome = Join-Path $Work 'home'
    $siteDir = Join-Path (Join-Path $workHome '.scons') 'site_scons'
    New-Item -ItemType Directory -Force -Path $fwParent, $siteDir | Out-Null
    $siteInit = @(
        'import os',
        'import SCons.Defaults',
        'SCons.Defaults.ConstructionEnvironment["ENV"]["SOURCE_DATE_EPOCH"] = os.environ["SOURCE_DATE_EPOCH"]'
    ) -join "`n"
    Set-Content -LiteralPath (Join-Path $siteDir 'site_init.py') -Value ($siteInit + "`n") -Encoding ASCII
    $dest = Join-Path $fwParent 'ziyan'
    Copy-Item -LiteralPath $Fw -Destination $dest -Recurse -Force
    $project = Join-Path $dest 'project'
    Get-ChildItem -LiteralPath $project -Directory -Filter 'build_*' -ErrorAction SilentlyContinue | Remove-Item -Recurse -Force
    foreach ($rel in @('src\lcpu_img.c', '.sconsign.dblite')) {
        $path = Join-Path $dest $rel
        if (Test-Path -LiteralPath $path) { Remove-Item -Force -Recurse -LiteralPath $path }
    }
}

function Build-Board([int]$BoardNo) {
    if ($BoardNo -eq 1) {
        $Board = 'sf32lb52-micband-v1'
        $Version = '1.15.50'
        $Panel = 'jdi'
    } else {
        $Board = 'sf32lb52-micband-v2'
        $Version = '2.15.50'
        $Panel = ''
    }
    $SdkDir = Join-Path $Deps "sdk-v$BoardNo"
    $Work = Join-Path $Deps "work-v$BoardNo"
    $WorkHome = Join-Path $Work 'home'
    $Src = Join-Path (Join-Path $Work 'firmware') 'ziyan'
    $Project = Join-Path $Src 'project'
    $Boards = Join-Path $Src 'boards'
    $OutDir = Join-Path (Join-Path $Root 'dist') "V$BoardNo-$Version-NON-OTA"
    $PatchFile = Join-Path (Join-Path $Fw 'sdk') "sifli-dayotag-v$BoardNo.patch"

    Ensure-Uv
    Initialize-Dirs
    $versionHeader = Join-Path (Join-Path $Fw 'src') 'micband_version.h'
    if (-not (Test-Path -LiteralPath $versionHeader)) { Fail "missing version header: $versionHeader" }
    if (-not (Select-String -LiteralPath $versionHeader -SimpleMatch 'MICBAND_FW_VERSION_TAIL ".15.50"' -Quiet)) {
        Fail 'version header is not .15.50'
    }

    Setup-Sdk $Board $SdkDir $PatchFile
    Install-Env $SdkDir
    Prepare-Source $Work

    Log "building V$BoardNo $Version ($Board)"
    $oldHome = $env:HOME
    $oldUserProfile = $env:USERPROFILE
    $env:HOME = $WorkHome
    $env:USERPROFILE = $WorkHome
    $env:TZ = 'UTC'
    try {
        $exportPs1 = Join-Path $SdkDir 'export.ps1'
        Push-Location -LiteralPath $SdkDir
        try {
            . $exportPs1 --profile default
            if ($LASTEXITCODE -ne 0) { Fail 'SDK export failed' }
            if ($Panel) {
                $checkScript = Join-Path (Join-Path $Src 'scripts') 'check_panel_config.py'
                $panelFile = Join-Path $SdkDir 'customer\peripherals\jdi387a\jdi387a.c'
                & python $checkScript --panel $Panel --file $panelFile
                if ($LASTEXITCODE -ne 0) { Fail 'panel config check failed' }
            }
            & scons -C $Project "--board=$Board" "--board_search_path=$Boards" "-j$Jobs"
            if ($LASTEXITCODE -ne 0) { Fail "build failed for V$BoardNo" }
        } finally {
            Pop-Location
        }
    } finally {
        if ($null -eq $oldHome) {
            Remove-Item Env:HOME -ErrorAction SilentlyContinue
        } else {
            $env:HOME = $oldHome
        }
        if ($null -eq $oldUserProfile) {
            Remove-Item Env:USERPROFILE -ErrorAction SilentlyContinue
        } else {
            $env:USERPROFILE = $oldUserProfile
        }
    }

    $built = Join-Path (Join-Path $Project "build_${Board}_hcpu") 'main.bin'
    if (-not (Test-Path -LiteralPath $built) -or ((Get-Item -LiteralPath $built).Length -eq 0)) {
        Fail "missing build output: $built"
    }
    New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
    Copy-Item -Force -LiteralPath $built -Destination (Join-Path $OutDir 'main.bin')
    $notices = Join-Path $Fw 'THIRD-PARTY-NOTICES.txt'
    Copy-Item -Force -LiteralPath $notices -Destination (Join-Path $OutDir 'THIRD-PARTY-NOTICES.txt')
    $size = (Get-Item -LiteralPath (Join-Path $OutDir 'main.bin')).Length
    Log "V$BoardNo artifact: $(Join-Path $OutDir 'main.bin') ($size bytes)"
}

function Print-Sha256 {
    $dist = Join-Path $Root 'dist'
    Push-Location -LiteralPath $dist
    try {
        Get-ChildItem -LiteralPath $dist -Recurse -Filter 'main.bin' -File |
            Sort-Object FullName |
            ForEach-Object {
                $hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $_.FullName).Hash.ToLowerInvariant()
                $rel = './' + ($_.FullName.Substring($dist.Length).TrimStart('\', '/') -replace '\\', '/')
                Write-Output "$hash  $rel"
            }
    } finally {
        Pop-Location
    }
}

function Clean-Outputs {
    $targets = @(
        (Join-Path $Root 'dist'),
        (Join-Path $Deps 'work-v1'),
        (Join-Path $Deps 'work-v2')
    )
    foreach ($target in $targets) {
        if (Test-Path -LiteralPath $target) { Remove-Item -Recurse -Force -LiteralPath $target }
    }
    Log "cleaned build artifacts (keeping dependency cache: $Deps)"
}

Initialize-Dirs
switch ($Action) {
    'deps' {
        Ensure-Uv
        Setup-Sdk 'sf32lb52-micband-v1' (Join-Path $Deps 'sdk-v1') (Join-Path (Join-Path $Fw 'sdk') 'sifli-dayotag-v1.patch')
        Install-Env (Join-Path $Deps 'sdk-v1')
        Setup-Sdk 'sf32lb52-micband-v2' (Join-Path $Deps 'sdk-v2') (Join-Path (Join-Path $Fw 'sdk') 'sifli-dayotag-v2.patch')
        Install-Env (Join-Path $Deps 'sdk-v2')
        Log "dependencies ready at $Deps"
    }
    'v1' { Build-Board 1 }
    'v2' { Build-Board 2 }
    'build' {
        Build-Board 1
        Build-Board 2
        Log 'done'
        Print-Sha256
    }
    'clean' { Clean-Outputs }
    default { Fail "usage: $0 {deps|v1|v2|build|clean} [--deps DIR] [--jobs N]" }
}
