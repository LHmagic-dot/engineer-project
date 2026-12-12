param([string]$Code='452+321+254+312',[string]$Gcc='gcc')
$ErrorActionPreference='Stop'
$oldTmp=$env:TMP
$oldTemp=$env:TEMP
$originalEncoding=[Console]::OutputEncoding
$dir=Join-Path $PSScriptRoot 'cmake-build-debug\host_tests'
[IO.Directory]::CreateDirectory($dir) | Out-Null
$exe=Join-Path $dir 'task_preview.exe'
Push-Location $PSScriptRoot
try{
    [Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
    $env:TMP=$env:TEMP=$dir
    & $Gcc -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tools/task_preview.c Core/Src/competition_task.c -o $exe
    if($LASTEXITCODE){throw 'Preview compilation failed'}
    & $exe $Code
    if($LASTEXITCODE){throw 'Task preview rejected'}
}finally{
    Pop-Location
    $env:TMP=$oldTmp
    $env:TEMP=$oldTemp
    [Console]::OutputEncoding=$originalEncoding
}
