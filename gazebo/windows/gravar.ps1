param(
    [ValidateRange(1, 600)][int]$Segundos = 90,
    [string]$Titulo
)
$ErrorActionPreference = 'Stop'
if (-not $Titulo) {
    $janela = Get-Process | Where-Object {
        $_.MainWindowTitle -like '*Gazebo Sim*'
    } | Select-Object -First 1
    if (-not $janela) { throw 'Abra a janela do Gazebo ou informe seu titulo com -Titulo.' }
    $Titulo = $janela.MainWindowTitle
}
$runtime = Join-Path $env:USERPROFILE 'gz-s500/.pixi/envs/default/Library/bin'
$raiz = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath
$resultados = Join-Path $raiz 'resultados\voo'
New-Item -ItemType Directory -Path $resultados -Force | Out-Null
$destino = Join-Path $resultados ("voo-" + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.mp4')
& (Join-Path $runtime 'ffmpeg.exe') -hide_banner -f gdigrab -framerate 20 -draw_mouse 0 -i "title=$Titulo" -t $Segundos -vf 'pad=ceil(iw/2)*2:ceil(ih/2)*2' -c:v libx264 -preset ultrafast -crf 23 -pix_fmt yuv420p $destino
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Output $destino
