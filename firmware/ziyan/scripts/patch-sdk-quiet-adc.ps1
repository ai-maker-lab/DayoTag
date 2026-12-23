# Suppress the unconditional ADC read log in SDK drv_adc.c.
# The original line is wrapped in MICBAND_ADC_VERBOSE_LOG so verbose logging can
# be restored from rtconfig when needed. A .micband-orig backup is kept on the
# first patch run.
param(
  [string]$SifliSdk = $env:SIFLI_SDK
)
$ErrorActionPreference = 'Stop'
if (-not $SifliSdk) { throw "SIFLI_SDK is not set (pass -SifliSdk or set the environment variable)" }

$adc = Join-Path $SifliSdk 'rtos\rtthread\bsp\sifli\drivers\drv_adc.c'
if (-not (Test-Path $adc)) { throw "Not found: $adc" }

$text = [IO.File]::ReadAllText($adc)
if ($text.Contains('MICBAND_ADC_VERBOSE_LOG')) {
  Write-Host 'Already patched (MICBAND_ADC_VERBOSE_LOG present), skipping'
  exit 0
}

$anchor = 'rt_kprintf("ch[%d]voltage=%d;\n", channel, *value);'
if (-not $text.Contains($anchor)) { throw "Anchor line not found; SDK version may differ: $anchor" }

Copy-Item -LiteralPath $adc -Destination "$adc.micband-orig" -Force
$replacement = @"
#ifdef MICBAND_ADC_VERBOSE_LOG
    rt_kprintf("ch[%d]voltage=%d;\n", channel, *value); /* micband ADC log: silent by default, see patch-sdk-quiet-adc.ps1 */
#endif
"@
$text = $text.Replace("    $anchor", $replacement.TrimEnd())
[IO.File]::WriteAllText($adc, $text)
Write-Host "Suppressed drv_adc per-read log (backup at drv_adc.c.micband-orig)"
