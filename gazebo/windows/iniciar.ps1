param(
    [switch]$Parar,
    [switch]$Ensaio,
    [switch]$Demonstracao,
    [switch]$Manual,
    [switch]$M2,
    [ValidateSet('R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'R7', 'R8')]
    [string]$Rota,
    [long]$Semente
)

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
    if ($M2 -and ($Manual -or $Demonstracao -or $Ensaio -or $Parar)) {
        throw 'Use -M2 como modo de operacao separado.'
    }
    $sementeInformada = $PSBoundParameters.ContainsKey('Semente')
    if (($Rota -or $sementeInformada) -and -not $M2) {
        throw 'Use -Rota e -Semente com -M2.'
    }
    $launcher = if ($M2) {
        Join-Path $raiz 'python/tarefas/2027/testar_m2_gazebo.py'
    } else {
        Join-Path $PSScriptRoot 'iniciar_sitl.py'
    }
    foreach ($arquivo in @($pixi, $manifesto, $launcher)) {
        if (-not (Test-Path -LiteralPath $arquivo -PathType Leaf)) {
            throw "Arquivo ausente: $arquivo"
        }
    }

    if ($Manual -and ($Demonstracao -or $Ensaio -or $Parar)) {
        throw 'Use -Manual como modo de operacao separado.'
    }
    [string[]]$modo = if ($M2) {
        if ($Rota) {
            '--rota'
            $Rota.ToUpperInvariant()
        }
        if ($sementeInformada) {
            '--semente'
            $Semente.ToString([System.Globalization.CultureInfo]::InvariantCulture)
        }
    } elseif ($Parar) {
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
    $utf8Anterior = $env:PYTHONUTF8
    Push-Location -LiteralPath $raiz
    try {
        if ($M2) {
            $env:PYTHONUTF8 = '1'
        }
        & $pixi run --no-install --locked --manifest-path $manifesto python -B -u $launcher @modo
        $codigo = $LASTEXITCODE
    } finally {
        Pop-Location
        if ($M2) {
            $env:PYTHONUTF8 = $utf8Anterior
        }
    }
    $logsSessao = if ($M2) { Join-Path $raiz 'resultados/m2-voos' } else { $resultados }
    Registrar "Processo finalizado com codigo $codigo. Logs em $logsSessao"
    exit $codigo
} catch {
    Registrar "Falha: $($_.Exception.Message)"
    exit 1
}
