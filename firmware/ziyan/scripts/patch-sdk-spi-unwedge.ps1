# Fix leaked SPI HAL lock in drv_spi.c error paths.
# The original error branches only reset State without stopping DMA or releasing
# the HAL lock; a failed DMA transfer leaves the driver permanently busy.
# This patch makes each error branch call micband_spi_unwedge(), which stops DMA,
# unlocks the HAL handle and clears the state and error code. A .micband-orig
# backup is kept on the first patch run.
param(
  [string]$SifliSdk = $env:SIFLI_SDK
)
$ErrorActionPreference = 'Stop'
if (-not $SifliSdk) { throw "SIFLI_SDK is not set (pass -SifliSdk or set the environment variable)" }

$spi = Join-Path $SifliSdk 'rtos\rtthread\bsp\sifli\drivers\drv_spi.c'
if (-not (Test-Path $spi)) { throw "Not found: $spi" }

$text = [IO.File]::ReadAllText($spi)
if ($text.Contains('micband_spi_unwedge')) {
  Write-Host 'Already patched (micband_spi_unwedge present), skipping'
  exit 0
}

$incAnchor = '#include <drv_log.h>'
if (-not $text.Contains($incAnchor)) { throw "Include anchor not found: $incAnchor" }
$stateAnchor = 'spi_handle->State = HAL_SPI_STATE_READY;'
$count = ([regex]::Matches($text, [regex]::Escape($stateAnchor))).Count
if ($count -ne 5) { throw "Unexpected State reset site count (expected 5, got $count); SDK version may differ" }

Copy-Item -LiteralPath $spi -Destination "$spi.micband-orig" -Force

$helper = @'
#include <drv_log.h>

/* Error-path recovery for SPI HAL: stop DMA, unlock the handle and clear state. */
static void micband_spi_unwedge(SPI_HandleTypeDef *hspi)
{
    HAL_SPI_DMAStop(hspi);
    __HAL_UNLOCK(hspi);
    hspi->State = HAL_SPI_STATE_READY;
    hspi->ErrorCode = HAL_SPI_ERROR_NONE;
}
'@

$text = $text.Replace($incAnchor, $helper)
$text = $text.Replace($stateAnchor, 'micband_spi_unwedge(spi_handle); /* stop DMA and unlock before clearing state */')
[IO.File]::WriteAllText($spi, $text)
Write-Host "Patched all 5 drv_spi error branches (backup at drv_spi.c.micband-orig)"
