# Says whether this computer is ready to build and run the characters. Changes nothing.
param([string]$GameDir=$(if ($env:TF_GAME_DIR) {$env:TF_GAME_DIR} else {'C:\Program Files (x86)\Activision\Transformers - The Game'}))
$projectRoot=Split-Path -Parent $PSScriptRoot
$script:problems=0
function Show-Check([bool]$Good,[string]$What,[string]$Fix) {
    if ($Good) {Write-Host "  ok    $What"} else {$script:problems++; Write-Host "  FAIL  $What" -ForegroundColor Red; Write-Host "        $Fix"}
}
function Test-Tool([string]$Name) {[bool](Get-Command $Name -CommandType Application -ErrorAction SilentlyContinue)}

Write-Host 'Tools'
Push-Location $projectRoot
try {
    $rust=if (Test-Tool 'rustc') {(& rustc -vV 2>$null) -join "`n"} else {''}
    $version=if ($rust -match 'release: (\d+\.\d+\.\d+)') {[version]$Matches[1]} else {[version]'0.0'}
    Show-Check ($version -ge [version]'1.96') "Rust $version" 'Install or update Rust: https://rustup.rs/'
    Show-Check ($rust -match 'host: x86_64-pc-windows-gnu') 'GNU toolchain is active here' 'rustup override set stable-x86_64-pc-windows-gnu'
    foreach ($tool in 'gcc','strip','objdump') {Show-Check (Test-Tool $tool) $tool 'Install WinLibs (https://winlibs.com/), put its bin folder on PATH, open a new window'}
    $fetched=$false
    if ($rust) {& cargo metadata --offline --locked --format-version 1 --filter-platform x86_64-pc-windows-gnu 2>$null | Out-Null; $fetched=$LASTEXITCODE -eq 0}
    Show-Check $fetched 'Rust libraries are downloaded' 'cargo fetch --locked'
} finally {Pop-Location}

Write-Host "Game files in $GameDir"
foreach ($file in 'Transformers.exe','Transformers_Hi.DAT','Transformers_Lo.DAT') {
    Show-Check (Test-Path -LiteralPath (Join-Path $GameDir $file) -PathType Leaf) $file 'Set TF_GAME_DIR to the folder the game is installed in (docs\INSTALL.md)'
}
$exe=Join-Path $GameDir 'Transformers.exe'
if (Test-Path -LiteralPath $exe -PathType Leaf) {
    $hash=(Get-FileHash -LiteralPath $exe -Algorithm SHA256).Hash
    Show-Check ($hash -eq '5aa3bd490f5b97f614a154fdca98cae845bb62c783c48e56042f19ac14aeefd0') 'supported build of the game' "Not the supported build. SHA-256: $hash (docs\INSTALL.md)"
}

Write-Host 'Computer'
$os=Get-CimInstance Win32_OperatingSystem
Show-Check ($os.FreePhysicalMemory -ge 3145728 -and $os.FreeVirtualMemory -ge 4194304) ('{0:N1} GB memory free' -f ($os.FreePhysicalMemory/1MB)) 'Close other programs: building needs 3 GB free'
$free=(Get-Item -LiteralPath $projectRoot).PSDrive.Free/1GB
Show-Check ($free -ge 5 -or (Test-Path (Join-Path $projectRoot 'target'))) ('{0:N0} GB disk space free' -f $free) 'The build needs about 5 GB, 15 GB with the test level'

if ($script:problems) {Write-Host "$($script:problems) problem(s) to fix."; exit 1}
Write-Host 'Ready. Next: .\tools\Build-Plugin.ps1 -Check'
exit 0
