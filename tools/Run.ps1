param(
    [ValidateSet('lab','smoke','browse','walk','pose','play','combat','rehearsal','dig-fail','digauto','blend','root-motion','jump','forms','course','flight','shoot','drive','skid','melee','climb','pickup','npc','duel','shield','boss','flydeath','dronedeath','energon','rehit','cardamage','altanim','propblast','proppush','propmelee','proppress','carblock','carrunover','aircrash','airwall','carprop','loco','combo','kickcombo','jumpslam','jumpslamnpc','cardrive','carturn','carbrake','carsteer','carhb','airheli','levelwall','dodgelive','dodgeaxes','blockfire','shockblock','firelive','fight','defend','aifight','aiwave','aiyard','megcharge','bombrun','wallhit','ai','brawl','pickup-ai','pickup-ai-creature','knock','camera','pad','keys','aicar','aitols','carcar','aiair','aihover','lock','tour','validate','catalog','audit-assets','audit-bindings','test')][string]$Mode='lab',
    [string]$GameDir='C:\Program Files (x86)\Activision\Transformers - The Game',
    [string]$Character='BumbleBee',
    [string]$Animation='',
    [ValidateRange(0,5)][int]$DigTerrain=2
)
$ErrorActionPreference='Stop'
$projectRoot=Split-Path -Parent $PSScriptRoot
$researchRoot=Join-Path (Split-Path -Parent $projectRoot) 'research'
if (-not (Test-Path $researchRoot)) {$researchRoot=Join-Path $projectRoot 'private'}  # ignored by git
# One heavy process at a time; the workspace can name more of them, one per line.
$heavy=@('Transformers','tf-testbed','tf-tool','cargo','rustc')+@(Get-Content (Join-Path $researchRoot 'heavy-processes.txt') -ErrorAction SilentlyContinue)
$os=Get-CimInstance Win32_OperatingSystem
if ($os.FreePhysicalMemory -lt 3145728 -or $os.FreeVirtualMemory -lt 4194304) {
    throw 'Less than 3 GiB physical or 4 GiB commit headroom. Free memory before building/running.'
}
$busy=Get-Process -Name $heavy -ErrorAction SilentlyContinue
if ($busy) {throw ('Another game/build/research process is active: '+(($busy.ProcessName | Sort-Object -Unique) -join ', '))}
$env:TF_GAME_DIR=$GameDir
# Play runs without the Vulkan validation layer: a Discord window share crashed inside it (access violation after
# vkGetSwapchainImagesKHR got a swapchain the layer did not know). Autotests keep it. DX12 is no way out: its
# ResizeBuffers fails on a window resize and Bevy quits. An explicit WGPU_VALIDATION / WGPU_DEBUG wins.
if ($Mode -eq 'lab') {
    if (-not $env:WGPU_VALIDATION) {$env:WGPU_VALIDATION='0'}
    if (-not $env:WGPU_DEBUG) {$env:WGPU_DEBUG='0'}
}
if ($Mode -in 'flight','aircrash','airwall' -and -not $PSBoundParameters.ContainsKey('Character')) {$Character='Starscream'}
# The standalone npc mode uses the roster's NPC (Check-Roster.ps1 lines 2-3) unless TF_NPC is set (HYG-7).
if ($Mode -eq 'npc' -and -not $env:TF_NPC) { $env:TF_NPC='DroneDefault' }
if ($Mode -eq 'npc' -and -not $env:TF_NPC_ENERGY) { $env:TF_NPC_ENERGY='5000' }
if ($Mode -eq 'airheli' -and -not $PSBoundParameters.ContainsKey('Character')) {$Character='Blackout'}
if ($Mode -in 'levelwall','dodgelive','firelive' -and -not $env:TF_LEVEL) {$env:TF_LEVEL='demotranquility'}
if ($Mode -eq 'shoot' -and -not $PSBoundParameters.ContainsKey('Character')) {$Character='EnergonDrone'}
if ($Mode -eq 'altanim' -and -not $PSBoundParameters.ContainsKey('Character')) {$Character='Blackout'}
if ($Mode -in 'root-motion','dig-fail','digauto' -and -not $PSBoundParameters.ContainsKey('Character')) {$Character='Scorponok'}
$env:TF_CHARACTER=$Character
$env:TF_DIG_TERRAIN=if ($Mode -eq 'dig-fail') {'1'} else {$DigTerrain.ToString()}
# The lab floor is all diggable (class 2): the native automatic dive (MOVE-7) would burrow Scorponok at spawn, so the
# harness opts out (TF_DIG_AUTO=0, counted as dig_auto_gated) except in the dig scenarios; an explicit TF_DIG_AUTO wins.
if (-not $env:TF_DIG_AUTO) { $env:TF_DIG_AUTO=if ($Mode -in 'dig-fail','digauto','lab','play') {'1'} else {'0'} }
if ($Animation) {$env:TF_ANIM=$Animation} else {Remove-Item Env:TF_ANIM -ErrorAction SilentlyContinue}
New-Item -ItemType Directory -Force -Path (Join-Path $researchRoot 'reports') | Out-Null
Push-Location $projectRoot
try {
    switch ($Mode) {
        'test' { & cargo test --offline --locked -p tf-formats -p tf-core -p tf-source -p tf-tool -p tf-bevy -p tf-capi }
        'validate' { & cargo run --offline --locked -p tf-tool -- validate }
        'catalog' { & cargo run --offline --locked -p tf-tool -- catalog (Join-Path $researchRoot 'reports\characters.json') }
        'audit-assets' { & cargo run --offline --locked -p tf-tool -- audit-assets (Join-Path $researchRoot 'reports\assets.json') }
        'audit-bindings' { & cargo run --offline --locked -p tf-tool -- audit-bindings (Join-Path $researchRoot 'reports\bindings.json') }
        'lab' { & cargo run --offline --locked -p tf-testbed }
        default { & cargo run --offline --locked -p tf-testbed -- --autotest $Mode --shots (Join-Path $researchRoot ('captures\'+$Mode)) }
    }
    if ($LASTEXITCODE -ne 0) {throw "Command failed with exit code $LASTEXITCODE"}
} finally {Pop-Location}
