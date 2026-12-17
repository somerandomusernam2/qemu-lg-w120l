# Run from PowerShell with MSYS2 UCRT64 GCC on PATH.
param([string]$Output = "$PSScriptRoot\build", [string]$Python = 'python')
$ErrorActionPreference='Stop'
$Output=[IO.Path]::GetFullPath($Output)
New-Item -ItemType Directory -Force -Path "$Output\companion" | Out-Null
& gcc -O2 -Wall -mwindows -s "$PSScriptRoot\w120l-control.c" -o "$Output\w120l-control.exe" -lws2_32 -lgdi32 -luser32 -lcomctl32
if($LASTEXITCODE){throw 'Controller compilation failed'}
& $Python -B "$PSScriptRoot\runtime.py" $Output
if($LASTEXITCODE){throw 'Runtime generation failed'}
foreach($file in 'manager.pyw','boot_radio.py','airphone.py','lgwire.py','lgtransfer.py','offline_apps.py','lgpackage.py','Counter.zip'){
    Copy-Item -LiteralPath "$PSScriptRoot\companion\$file" -Destination "$Output\companion" -Force
}
foreach($file in 'run.bat','run-modified.bat','run-save.bat'){
    Copy-Item -LiteralPath "$PSScriptRoot\$file" -Destination $Output -Force
}
Write-Output "Built controls, runtime and launchers in $Output"

