# RTKの試験導入（2026-11-02）

Windows PCへ **rtk-ai/rtk 1.1.0** をインストールし、ユーザー全体のCodex連携を登録した。自動適用については、Codex再起動後のユーザーによるフック確認・承認が必要。現在のチャットで自動書き換えが動作しているとは確認していない。

## 導入内容

- 公式推奨のWindowsパッケージ `winget install --id rtk-ai.rtk --exact --source winget --scope user` を使用。ダウンロード時にパッケージのハッシュ検証に成功。
- 実行ファイル：`C:\Users\money\AppData\Local\Microsoft\WinGet\Packages\rtk-ai.rtk_Microsoft.Winget.Source_8wekyb3d8bbwe\rtk.exe`
- WindowsのユーザーPATHへインストール先が登録された。既存のCodexプロセスには古いPATHが残るため、完全終了して起動し直す。
- `rtk init --global --codex` を実行し、`C:\Users\money\.codex\hooks.json`、`RTK.md`、`AGENTS.md` を新規作成。導入前に3ファイルとも存在しなかったことを確認した。
- Codex CLIは `0.166.0-alpha.5.1`。`hooks` 機能は `stable / true` だった。
- `C:\Users\money\AppData\Roaming\rtk\config.toml` を新規作成し、`[hooks] exclude_commands = ["ls", "grep"]` を設定。これらのUnix実行ファイルは現在のPATHにないため、PowerShellの別名等を壊さないよう自動変換を除外した。`rg`、Git、読み取り、テスト等は利用可能。
- テレメトリーは既定のOFFのまま。API用プロキシの追加や、Codexの権限設定の変更は行っていない。

## 試用結果

`verification.json` と `gain-trial.json` に保存。

- `rtk read` によるファイル読み取りに成功。
- 既存の9項目の表示補正試験を `rtk test` 経由で実行して成功。テスト出力は1,178バイトから125バイトへ縮小した。
- 意図的に発生させたエラーについて、終了コードが非ゼロであることとエラーメッセージが残ることを確認。
- 上記3件について、RTKの推定値では入力1,298 → 出力1,033、約20.4%削減。これはRTKが扱ったコマンド出力の概算で、会話全体のトークン量や課金額の削減率ではない。
- ネイティブのCodexフックへ正規形式の入力を渡し、`git` → `rtk git`、`rg` → `rtk rg` に変換することを確認。PowerShellの `Get-ChildItem` は変更しない。除外設定後は `ls` も変更しない。

試用統計は他の確認作業と混ざらないよう、試用プロセス内だけ `RTK_DB_PATH` を `trial-metrics.sqlite3` に指定した。全体の環境変数は変更していない。

## 次の操作

1. Codexアプリを完全終了して起動し直す。
2. 新しいフックの確認が表示されたら、`rtk hook codex` の内容を確認して承認する。CLIの場合は `/hooks` で確認できる。
3. その後の対応コマンドで自動圧縮を試す。統計は新しく開いたPowerShellで `rtk gain` を実行すると確認できる。

フックの承認はユーザー側の確認手順として残しており、信頼設定をこちらから書き換えて自動承認する操作は行っていない。

## 戻す方法

新しいPowerShellで次を実行する。

```powershell
rtk init --global --codex --uninstall
winget uninstall --id rtk-ai.rtk --exact --source winget
```

今回新規作成したRTK設定は `C:\Users\money\AppData\Roaming\rtk\config.toml` に残る場合がある。完全に戻す際は、後から追加した設定がないことを確認してこのファイルも取り除く。プロジェクトの `sources/` は導入対象外。

## 参照

- [RTKリポジトリ](https://github.com/rtk-ai/rtk)
- [導入した版のCodex連携仕様](https://github.com/rtk-ai/rtk/blob/v1.1.0/hooks/codex/README.md)
- [OpenAI公式：フックの確認と信頼](https://learn.chatgpt.com/docs/hooks#review-and-trust-hooks)
