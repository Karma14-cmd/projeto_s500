param([switch]$Parar, [switch]$Ensaio, [switch]$Demonstracao, [switch]$Manual)

$ErrorActionPreference = 'Stop'
$raiz = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath
$resultados = Join-Path $raiz 'resultados\voo'
New-Item -ItemType Directory -Path $resultados -Force | Out-Null
$log = Join-Path $resultados 'inicio.log'

function Registrar($Mensagem) {
    Write-Host "[S500] $Mensagem"
    Add-Content -LiteralPath $log -Value "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $Mensagem"
}

try {
    $pixi = if (Get-Command pixi -ErrorAction SilentlyContinue) {
        (Get-Command pixi).Source
    } elseif (Test-Path -LiteralPath (Join-Path $env:LOCALAPPDATA 'pixi/bin/pixi.exe')) {
        Join-Path $env:LOCALAPPDATA 'pixi/bin/pixi.exe'
    } else {
        Join-Path $env:USERPROFILE 'AppData/Local/pixi/bin/pixi.exe'
    }
    $manifesto = Join-Path $env:USERPROFILE 'gz-s500/pixi.toml'
    $launcher = Join-Path $PSScriptRoot 'iniciar_sitl.py'
    foreach ($arquivo in @($pixi, $manifesto, $launcher)) {
        if (-not (Test-Path -LiteralPath $arquivo -PathType Leaf)) {
            throw "Arquivo ausente: $arquivo"
        }
    }

    if ($Manual -and ($Demonstracao -or $Ensaio -or $Parar)) {
        throw 'Use -Manual como modo de operacao separado.'
    }
    [string[]]$modo = if ($Parar) {
        @('--parar', '--pasta-sessao', $resultados)
    } elseif ($Demonstracao) {
        @('--demonstracao')
    } elseif ($Ensaio) {
        @('--gui', '--ensaio')
    } elseif ($Manual) {
        @('--manual')
    } else {
        @('--gui', '--controle', '--pasta-sessao', $resultados)
    }

    Registrar "Abrindo o ambiente instalado. Modo: $($modo -join ' ')"
    Push-Location -LiteralPath $raiz
    try {
        & $pixi run --no-install --locked --manifest-path $manifesto python -B -u $launcher @modo
        $codigo = $LASTEXITCODE
    } finally {
        Pop-Location
    }
    Registrar "Processo finalizado com codigo $codigo. Logs em $resultados"
    exit $codigo
} catch {
    Registrar "Falha: $($_.Exception.Message)"
    exit 1
}
