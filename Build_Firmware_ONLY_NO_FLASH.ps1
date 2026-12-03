$ErrorActionPreference='Stop'
$cmake='D:\Clion\CLion 2025.1.3\bin\cmake\win\x64\bin\cmake.exe'
$source=$PSScriptRoot
$build=Join-Path $PSScriptRoot 'cmake-build-debug'
& $cmake -S $source -B $build -G Ninja '-DCMAKE_MAKE_PROGRAM=D:/Clion/CLion 2025.1.3/bin/ninja/win/x64/ninja.exe' -DCMAKE_BUILD_TYPE=Debug
if($LASTEXITCODE -ne 0){throw 'Configure failed'}
& $cmake --build $build
if($LASTEXITCODE -ne 0){throw 'Build failed'}
Get-ChildItem -LiteralPath $build -File | Where-Object Extension -in '.elf','.bin','.hex' | Get-FileHash -Algorithm SHA256
