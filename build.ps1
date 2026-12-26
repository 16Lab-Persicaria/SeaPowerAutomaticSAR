param(
    [string]$SteamApps = 'C:\Program Files (x86)\Steam\steamapps',
    [string]$SeaPowerManagedDir = "$SteamApps\common\Sea Power\Sea Power_Data\Managed",
    [string]$AnchorChainDll = "$SteamApps\workshop\content\1286220\3380210757\AnchorChain.dll",
    [string]$HarmonyDll = (Join-Path (Split-Path (Split-Path $SeaPowerManagedDir)) 'BepInEx\core\0Harmony.dll'),
    [string]$OutputDir = "$PSScriptRoot\dist"
)

dotnet build "$PSScriptRoot\src\AutomaticSar.csproj" -c Release -o $OutputDir `
    "-p:SeaPowerManagedDir=$SeaPowerManagedDir" `
    "-p:AnchorChainDll=$AnchorChainDll" `
    "-p:HarmonyDll=$HarmonyDll"

if ($LASTEXITCODE -ne 0) { throw "Build failed ($LASTEXITCODE)" }
