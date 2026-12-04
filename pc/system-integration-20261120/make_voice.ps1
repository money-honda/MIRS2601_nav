# Run with Windows PowerShell to generate the fixed Japanese prompt locally.
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Runtime.WindowsRuntime
$null = [Windows.Media.SpeechSynthesis.SpeechSynthesizer, Windows.Media.SpeechSynthesis, ContentType=WindowsRuntime]
$null = [Windows.Media.SpeechSynthesis.SpeechSynthesisStream, Windows.Media.SpeechSynthesis, ContentType=WindowsRuntime]
$asTask = [System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {
    $_.Name -eq 'AsTask' -and $_.IsGenericMethodDefinition -and $_.GetParameters().Count -eq 1 -and
    $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncOperation`1'
} | Select-Object -First 1
$synth = New-Object Windows.Media.SpeechSynthesis.SpeechSynthesizer
try {
    $voice = [Windows.Media.SpeechSynthesis.SpeechSynthesizer]::AllVoices |
        Where-Object { $_.Language -like 'ja-*' } | Select-Object -First 1
    if (-not $voice) { throw 'No local Japanese voice is installed.' }
    $synth.Voice = $voice
    # Read the UTF-8 prompt shared by the server.
    $source = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'server.py') -Raw -Encoding UTF8
    $match = [regex]::Match($source, "(?m)^PROMPT = '([^']+)'")
    if (-not $match.Success) { throw 'Prompt was not found.' }
    $operation = $synth.SynthesizeTextToStreamAsync($match.Groups[1].Value)
    $taskMethod = $asTask.MakeGenericMethod([Windows.Media.SpeechSynthesis.SpeechSynthesisStream])
    $task = $taskMethod.Invoke($null, @($operation))
    $task.Wait()
    $audio = [System.IO.WindowsRuntimeStreamExtensions]::AsStreamForRead($task.Result)
    $out = [System.IO.File]::Create((Join-Path $PSScriptRoot 'content/greeting.wav'))
    try { $audio.CopyTo($out) } finally { $out.Dispose(); $audio.Dispose() }
} finally { $synth.Dispose() }
