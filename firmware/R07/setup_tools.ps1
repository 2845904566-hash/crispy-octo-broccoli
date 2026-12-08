param([switch]$WithTests)
$ErrorActionPreference = 'Stop'
$toolsRoot = Join-Path $env:PUBLIC 'RobotTools/H743'
New-Item -ItemType Directory -Force -Path $toolsRoot | Out-Null
$gcc = Join-Path $toolsRoot 'bin/arm-none-eabi-gcc.exe'
if (-not (Test-Path -LiteralPath $gcc)) {
    $archive = Join-Path $toolsRoot 'arm-gnu-toolchain-14.3.rel1-win64.zip'
    $url = 'https://developer.arm.com/-/media/Files/downloads/gnu/14.3.rel1/binrel/arm-gnu-toolchain-14.3.rel1-mingw-w64-x86_64-arm-none-eabi.zip'
    Write-Host 'Downloading official Arm GNU Toolchain 14.3.Rel1...'
    & curl.exe -L --fail --retry 2 --connect-timeout 20 --output $archive $url
    if ($LASTEXITCODE -ne 0) { throw 'Toolchain download failed.' }
    Expand-Archive -LiteralPath $archive -DestinationPath $toolsRoot -Force
}
$envPython = Join-Path $toolsRoot 'python_env/Scripts/python.exe'
if (-not (Test-Path -LiteralPath $envPython)) {
    $systemPython = (Get-Command python.exe -ErrorAction Stop).Source
    & $systemPython -m venv (Join-Path $toolsRoot 'python_env')
    if ($LASTEXITCODE -ne 0) { throw 'Python environment creation failed.' }
}
& $envPython -m pip install pyserial==3.5 pyocd==0.46.1 libusb-package==1.0.30.1
if ($LASTEXITCODE -ne 0) { throw 'Python dependencies install failed.' }
if ($WithTests -and -not (Test-Path -LiteralPath 'C:/msys64/ucrt64/bin/gcc.exe') -and -not (Get-Command gcc.exe -ErrorAction SilentlyContinue)) {
    & winget.exe install --id MSYS2.MSYS2 --exact --silent --accept-package-agreements --accept-source-agreements
    if ($LASTEXITCODE -ne 0) { throw 'MSYS2 install failed.' }
    & 'C:/msys64/usr/bin/bash.exe' -lc 'pacman -S --needed --noconfirm mingw-w64-ucrt-x86_64-gcc'
    if ($LASTEXITCODE -ne 0) { throw 'Native GCC install failed.' }
}
& $gcc --version
& $envPython -m pyocd --version
Write-Host 'Ready. Use 01_build.cmd, 02_panel.cmd, 03_flash.cmd.'
