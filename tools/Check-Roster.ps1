param([switch]$Expanded, [switch]$AdditionalOnly, [string[]]$Characters=@(), [ValidateSet('rehearsal','jump','forms','shoot','melee','climb','pickup','npc')][string]$Mode='rehearsal')
if ($Mode -eq 'npc' -and -not $env:TF_NPC) { $env:TF_NPC='DroneDefault' }
if ($Mode -eq 'npc' -and -not $env:TF_NPC_ENERGY) { $env:TF_NPC_ENERGY='5000' }
$ErrorActionPreference='Stop'
$projectRoot=Split-Path -Parent $PSScriptRoot
$researchRoot=Join-Path (Split-Path -Parent $projectRoot) 'research'
if (-not (Test-Path $researchRoot)) {$researchRoot=Join-Path $projectRoot 'private'}  # ignored by git
# One heavy process at a time; the workspace can name more of them, one per line.
$heavy=@('Transformers','tf-testbed','tf-tool','cargo','rustc')+@(Get-Content (Join-Path $researchRoot 'heavy-processes.txt') -ErrorAction SilentlyContinue)
$roster=@('BumbleBee','BumbleBee07','Ironhide','Jazz','OptimusPrime','Barricade','Blackout','Starscream','Megatron','Scorponok','G1OptimusPrime','OptimusPrime01','G1Megatron','Jazz01','Starscream01')
if ($Expanded -or $AdditionalOnly) {
    $originalRoster=$roster
    $scope=Get-Content -Raw (Join-Path $researchRoot 'reports\playability-scope.json') | ConvertFrom-Json
    $roster=@($scope.families | ForEach-Object {$_.root})
    if ($roster.Count -ne 35) {throw 'Expected 35 distinct root families in verified scope report'}
    if ($AdditionalOnly) {$roster=@($roster | Where-Object {$_ -notin $originalRoster})}
}
if ($Characters.Count) {$roster=$Characters}
$run=Join-Path $researchRoot ('captures\roster-'+[DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds())
New-Item -ItemType Directory -Force -Path $run | Out-Null
$results=@()
Push-Location $projectRoot
try {
    foreach ($character in $roster) {
        $os=Get-CimInstance Win32_OperatingSystem
        if ($os.FreePhysicalMemory -lt 3145728 -or $os.FreeVirtualMemory -lt 4194304) {throw 'Insufficient memory headroom'}
        $busy=Get-Process -Name $heavy -ErrorAction SilentlyContinue
        if ($busy) {throw 'Another heavy process is active'}
        $env:TF_CHARACTER=$character
        $env:TF_DIG_TERRAIN='2'
        # Native automatic dive off on the all-diggable lab floor (MOVE-7 harness opt-out, counted).
        if (-not $env:TF_DIG_AUTO_ROSTER) { $env:TF_DIG_AUTO='0' }
        Remove-Item Env:TF_ANIM -ErrorAction SilentlyContinue
        $shots=Join-Path $run $character
        & '.\target\debug\tf-testbed.exe' --autotest $Mode --shots $shots *> (Join-Path $run ($character+'.log'))
        $code=$LASTEXITCODE
        $report=Get-ChildItem -LiteralPath $shots -Recurse -Filter ($Mode+'-result.json') | Select-Object -First 1
        $data=if ($report) {Get-Content -Raw -LiteralPath $report.FullName | ConvertFrom-Json} else {$null}
        $results += [pscustomobject]@{character=$character;passed=($code -eq 0 -and $data.passed);exit_code=$code;report=$report.FullName;error=$(if ($Mode -eq 'jump') {$data.failure} elseif ($Mode -eq 'shoot') {($data.shooting.refused | ConvertTo-Json -Compress)} elseif ($Mode -eq 'melee' -or $Mode -eq 'climb' -or $Mode -eq 'pickup' -or $Mode -eq 'npc') {($data.missing -join ',')} else {$data.rehearsal.error});stage=$data.rehearsal.stage}
        Write-Output ($character+': '+$results[-1].passed+' '+$results[-1].error)
        [pscustomobject]@{scope=('Real-input '+$Mode+', not original-runtime fidelity');expected=$roster.Count;completed=$results.Count;results=$results} | ConvertTo-Json -Depth 8 | Set-Content -LiteralPath (Join-Path $run 'roster-results.json')
    }
} finally {Pop-Location}
$failed=@($results | Where-Object {-not $_.passed})
Write-Output ($Mode+': '+($results.Count-$failed.Count)+'/'+$results.Count+' passed; '+$run)
if ($failed.Count) {exit 1}
