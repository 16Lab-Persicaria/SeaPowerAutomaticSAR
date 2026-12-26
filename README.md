# Automatic SAR for Sea Power

## Requirements / 构建依赖

- Windows · PowerShell · .NET SDK 8.0.425
- Sea Power 0.9.3 (public build 26712472)
- AnchorChain 1.3.2 (`AnchorChain.dll`)
- Harmony 2.9.0 (`BepInEx\core\0Harmony.dll`)

## Build / 构建命令

```powershell
.\build.ps1 -SteamApps 'C:\Program Files (x86)\Steam\steamapps'
```

## Output / 输出

```text
dist/
├── AutomaticSAR.dll
├── AutomaticSAR.pdb
└── AutomaticSAR.deps.json
```
