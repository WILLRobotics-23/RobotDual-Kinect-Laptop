$ErrorActionPreference = "Stop"

$Carpeta = Split-Path -Parent $MyInvocation.MyCommand.Path
$Fuente = Join-Path $Carpeta "KinectSender.cs"
$Ejecutable = Join-Path $Carpeta "KinectSender.exe"
$KinectDll = "C:\Program Files\Microsoft SDKs\Kinect\v2.0_1409\Assemblies\Microsoft.Kinect.dll"
$Compilador = "C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
$Proyecto = Split-Path -Parent $Carpeta
$Python = Join-Path $Proyecto ".venv\Scripts\python.exe"
$AnalizadorRgb = Join-Path $Proyecto "analizador_gripper_rgb.py"
$ModeloManos = Join-Path $Proyecto "models\hand_landmarker.task"
$IpRaspberry = if ($args.Count -gt 0) { $args[0] } else { "192.168.50.20" }
$Puerto = if ($args.Count -gt 1) { $args[1] } else { "5005" }

if (-not (Test-Path $KinectDll)) {
    throw "No se encontro Microsoft.Kinect.dll. Instale Kinect SDK 2.0."
}

if (-not (Test-Path $Compilador)) {
    throw "No se encontro el compilador C# de .NET Framework."
}

foreach ($Ruta in @($Python, $AnalizadorRgb, $ModeloManos)) {
    if (-not (Test-Path $Ruta)) {
        throw "No se encontro el componente RGB requerido: $Ruta"
    }
}

$DebeCompilar = -not (Test-Path $Ejecutable)

if (-not $DebeCompilar) {
    $DebeCompilar = (Get-Item $Fuente).LastWriteTimeUtc -gt (Get-Item $Ejecutable).LastWriteTimeUtc
}

if ($DebeCompilar) {
    Write-Host "Compilando KinectSender..."
    & $Compilador /nologo /target:exe /platform:x64 /optimize+ `
        /reference:"$KinectDll" /reference:System.Drawing.dll `
        /out:"$Ejecutable" "$Fuente"

    if ($LASTEXITCODE -ne 0) {
        throw "No se pudo compilar KinectSender."
    }
}

Write-Host "Iniciando reconocimiento RGB de manos..."
$ProcesoRgb = Start-Process `
    -FilePath $Python `
    -ArgumentList @($AnalizadorRgb, "--destino", $IpRaspberry, "--puerto", $Puerto) `
    -WorkingDirectory $Proyecto `
    -WindowStyle Hidden `
    -PassThru

try {
    Start-Sleep -Seconds 2
    Write-Host "Enviando esqueleto y gripper RGB a $IpRaspberry`:$Puerto"
    & $Ejecutable $IpRaspberry $Puerto 5010
}
finally {
    if ($null -ne $ProcesoRgb -and -not $ProcesoRgb.HasExited) {
        Stop-Process -Id $ProcesoRgb.Id
    }
}
