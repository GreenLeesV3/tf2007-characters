# Builds the characters as a plug-in library for other games into dist\ (outside git), with the example host.
#   .\tools\Build-Plugin.ps1                      library, header, import library, example host
#   .\tools\Build-Plugin.ps1 -Check               also runs the example host's scripted check (no window)
#   .\tools\Build-Plugin.ps1 -Release             optimised build (the first one compiles everything again)
param([switch]$Release,[switch]$Check,[string[]]$Character=@('BumbleBee'))
$ErrorActionPreference='Stop'
$projectRoot=Split-Path -Parent $PSScriptRoot
$os=Get-CimInstance Win32_OperatingSystem
if ($os.FreePhysicalMemory -lt 3145728 -or $os.FreeVirtualMemory -lt 4194304) {
    throw 'Less than 3 GiB physical or 4 GiB commit headroom. Free memory before building/running.'
}
$busy=Get-Process -Name Transformers,tf-testbed,tf-tool,cargo,rustc -ErrorAction SilentlyContinue
if ($busy) {throw ('Another game/build process is active: '+(($busy.ProcessName | Sort-Object -Unique) -join ', '))}
$dist=Join-Path $projectRoot 'dist'
Push-Location $projectRoot
try {
    # Typed: an array of one that comes out of an if is a plain string, passed on letter by letter.
    [string[]]$profileArgs=if ($Release) {'--release'} else {@()}
    & cargo build --offline --locked -p tf-capi @profileArgs
    if ($LASTEXITCODE -ne 0) {throw 'The library did not build.'}
    $built=Join-Path $projectRoot ('target\'+$(if ($Release) {'release'} else {'debug'}))
    New-Item -ItemType Directory -Force -Path $dist | Out-Null
    & strip --strip-debug -o (Join-Path $dist 'tf_characters.dll') (Join-Path $built 'tf_characters.dll')
    if ($LASTEXITCODE -ne 0) {throw 'strip failed.'}
    Copy-Item (Join-Path $built 'libtf_characters.dll.a') $dist
    Copy-Item 'crates\tf-capi\include\tf_characters.h' $dist
    & gcc -O2 -Wall -Wextra -I $dist examples\host-c\host.c -o (Join-Path $dist 'host.exe') -L $dist -ltf_characters -lopengl32 -lgdi32 -luser32
    if ($LASTEXITCODE -ne 0) {throw 'The example host did not compile.'}
    # The library must not need the compiler's own DLLs on another machine.
    $needs=& objdump -p (Join-Path $dist 'tf_characters.dll') | Select-String 'DLL Name: (\S+)' | ForEach-Object {$_.Matches[0].Groups[1].Value}
    $foreign=$needs | Where-Object {$_ -match '^(libgcc|libwinpthread|libstdc)'}
    if ($foreign) {throw ('tf_characters.dll needs '+($foreign -join ', '))}
    if ($Check) {
        $shots=Join-Path $dist 'check'
        foreach ($c in ($Character -split ',')) {
            New-Item -ItemType Directory -Force -Path (Join-Path $shots $c) | Out-Null
            & (Join-Path $dist 'host.exe') --check $c (Join-Path $shots $c)
            if ($LASTEXITCODE -ne 0) {throw "The example host failed with $c."}
        }
    }
    Get-ChildItem $dist -File | Select-Object Name,Length
} finally {Pop-Location}
