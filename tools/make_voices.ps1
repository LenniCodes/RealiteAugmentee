# Génère les répliques du jeu (assets/sounds/voice_*.wav) avec la synthèse vocale de Windows.
# Usage (PowerShell Windows) : powershell -ExecutionPolicy Bypass -File tools\make_voices.ps1
# Ne génère que les répliques absentes : vos enregistrements ne sont jamais écrasés.
param([string]$OutDir = "$PSScriptRoot\..\assets\sounds", [string]$Voice = "Microsoft Hortense Desktop")

Add-Type -AssemblyName System.Speech
$lines = [ordered]@{
  "voice_level1"  = "Niveau un. Bobby se réveille. Écrase Larry avant qu'il ne s'emmure !"
  "voice_level2"  = "Niveau deux. Attention, Larry a découvert les trampolines."
  "voice_level3"  = "Niveau trois. Des murs à pics... et Evil Larry veut sa revanche. Bonne chance."
  "voice_lost"    = "Raté ! On recommence."
  "voice_victory" = "Larry est écrasé pour de bon. Bobby triomphe !"
}

New-Item -ItemType Directory -Force $OutDir | Out-Null
$synth = New-Object System.Speech.Synthesis.SpeechSynthesizer
try { $synth.SelectVoice($Voice) } catch { Write-Warning "Voix '$Voice' absente, voix par defaut utilisee" }
$synth.Rate = 1
$format = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(44100, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono)
foreach ($name in $lines.Keys) {
  $dir = (Resolve-Path $OutDir).ProviderPath
  $path = Join-Path $dir "$name.wav"
  # Ne remplace jamais un enregistrement : ni voice_X.wav, ni le dialogue voice_X_bobby/larry.wav.
  if ((Test-Path $path) -or (Test-Path (Join-Path $dir "$($name)_bobby.wav")) -or (Test-Path (Join-Path $dir "$($name)_larry.wav"))) {
    Write-Output "deja present, garde : $name"
    continue
  }
  $synth.SetOutputToWaveFile($path, $format)
  $synth.Speak($lines[$name])
  Write-Output "$path"
}
$synth.SetOutputToNull()
$synth.Dispose()
