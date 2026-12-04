# MIRS：移動・測定・アンケート・ゲームの連携

走行は既存のROS2プログラムに任せ、別のPythonアプリで対話の順番とHTMLの表示を管理します。

```
目的地へ移動 → 到着・停止指令の確認 → 表情認識・指標算出
→ アンケートHTML → ゲームの提案 → 本人が参加を選択 → ゲームHTML → 終了
```

初期設定は **demo（模擬）モード** です。機体へ接続せず、カメラも開きません。模擬値35を使うことを画面・記録の両方に明記しています。

## まずPCで試す

Python 3.10以上を使い、フォルダー全体を保持してください。デモに追加パッケージは必要ありません。

```powershell
cd "C:\Users\money\.codex\.chatgpt-projects\g-p-6abde60f6878819188153300a7a7865d\outputs\mirs_interaction"
python main.py --open-browser
```

ブラウザで `http://127.0.0.1:8790` を開きます。「開始する」→アンケート回答→「やってみる」または「今回はしない」を操作できます。サンプルゲームはボタンを5回押すと終了します。終了は起動したターミナルで `Ctrl+C`。

Piでも同じフォルダーを配置し、`python3 main.py --mode demo` で試せます。このアプリの配置・起動作業はPiではまだ行っていません。

## Pythonファイルの担当

|ファイル|担当|
|---|---|
|main.py|起動。demo/liveの選択とブラウザ用サーバー|
|interaction_config.py|設定ファイルの読込・検証|
|interaction_manager.py|移動、測定、アンケート、提案、ゲームの順番|
|navigation_client.py|既存の移動APIへの接続。ROSトピックを直接発行しない|
|stress_analyzer.py|模擬測定、または別プロセスで測定プログラムを実行|
|mental_detect_adapter.py|共有GitHubの測定値を一定時間受け取る接続処理|
|web_server.py|HTML配信、回答・参加・終了の受付|
|session_store.py|セッションごとの結果をJSON保存|
|configure_camera.py|既存の表情認識プログラムの保存先を登録|
|check_environment.py|表情認識のファイルと依存パッケージの確認|

`content/` にアンケートとゲームの例、`web/` に表示用画面とJavaScript接続部があります。

## 既存の表情認識との接続

参照したリポジトリ：
[maki235719/MIRS2601_mental-detect](https://github.com/maki235719/MIRS2601_mental-detect)

確認したcommitは `176af59b155d0eb54449d814a9a27d3c71a5f016`、`peroson_detect.py` のSHA256は `d87bab2c215c99c86f8c5bf3c6cd41f46ba08b7de890c347d33a4ed665edea5f` です。旧保存版に不足していた `config.py` は、この最新版には存在しました。

元の表情認識を動かすPython環境で、元リポジトリの環境構築手順・依存パッケージ・モデルを準備してください。連携アプリはそれらを自動インストールしません。今回の作成環境ではカメラ用パッケージが揃っておらず、実カメラでの測定は未検証です。

連携アプリと元プログラムを同じPythonで実行する場合は、両方の要件が合うPython 3.10〜3.12の環境を使ってください。元プログラムの案内はPython 3.8〜3.12推奨です。Python 3.14で確認したのは追加依存のないデモと連携部のテストです。

次に、元プログラムの実際の保存先を登録します。`/実際の保存先/...` は自分の環境のパスへ置き換えてください。

```bash
python3 check_environment.py --source "/実際の保存先/MIRS2601_mental-detect/peroson_detect.py"
python3 configure_camera.py --source "/実際の保存先/MIRS2601_mental-detect/peroson_detect.py"
```

`interaction_settings.local.json` が生成されます。登録だけでは模擬モードのままです。更新する場合は `configure_camera.py` に `--overwrite` を付けます。

接続処理は元ファイルを編集せず、元の `stress_history.append(...)` の測定値を受け取ります。較正後の測定開始から既定10秒・最低8件を集計し、その平均を `stress_index` とします。元の指標計算式は変更しません。人物IDが途中で変わった場合や顔の測定値がない場合は、成功値を返さずエラーにします。

元プログラムのコンソールSTAI質問はこの実行時だけ無効にし、今回のHTMLアンケートへ進みます。原本や `stress_config.json` のモードは書き換えません。測定CSV、グラフ、人物プロファイルなど原プログラムの出力は `data/<session_id>/analysis/` に分け、モデルキャッシュは `data/models/` を共用します。DeepFace等の独自キャッシュは元ライブラリの設定に従います。

指標の数式や精度を検証した実装ではなく、既存プログラムとの連携部分です。ソースの構造が変わった場合は、推測で実行せず対応外として停止します。

## 実機で使うとき

既存のROS2走行システムが起動し、`http://127.0.0.1:8767/status` に接続できる環境で使用します。Pi上でまとめて動かす構成を想定しています。PC上で動かす場合は、走行APIのSSH転送と、カメラを実行する端末の配置を合わせてください。

```bash
python3 main.py --config interaction_settings.local.json --mode live --open-browser
```

**liveモードで目的地を入力して「開始する」を押すと、実際の移動を要求します。** アプリの起動だけでは走行しません。現在の機体では右モーター不動が未解決なので、この作成作業で実走行を試してはいません。

走行接続は既存の `preview → start → heartbeat → status` を使用します。自分が開始した走行の到着と停止指令を確認してから測定へ進みます。古い状態、別の走行、移動エラーではアンケートへ進みません。開始要求の通信断では、目的地が一致する進行中の走行を停止するよう試みます。元の走行側の通信監視・停止処理は維持します。停止指令の確認は、エンコーダーなしでの実速度測定を意味しません。

表示画面を閉じる、または通信が途切れると処理を中止します。移動中は既存APIへ停止を要求し、測定中は起動した測定プロセスを終了します。カメラが他のプレビューで使用中なら、その処理を終了してから測定してください。

## HTMLを追加・差し替える

アンケート・ゲームは `interaction_settings.json`、または使用中の `.local.json` で登録します。HTML以外の画像・CSS・JavaScriptも `content/` の下に配置できます。

```json
"survey_html": "survey.html",
"games": [
  {"id": "game_a", "title": "ゲームA", "html": "games/game_a.html", "description": "ゲームの説明"},
  {"id": "game_b", "title": "ゲームB", "html": "games/game_b.html", "description": "ゲームの説明"}
]
```

各HTMLへ次のスクリプトを読み込みます。

```html
<script src="/interaction-sdk.js"></script>
```

アンケートの送信時：

```javascript
await MIRSInteraction.submitSurvey({
  self_report_stress: 4,
  preferred_game_id: "game_a"
});
```

ゲームが終了したとき：

```javascript
await MIRSInteraction.finishGame({completed: true, score: 120});
```

これらのHTMLはアプリの画面内で開いてください。直接ファイルを開くとセッション情報がないため受付されません。登録を変更したらアプリを再起動します。

ゲームの第一候補は登録順を基本にし、回答に有効な `preferred_game_id` があればそれを優先します。提案だけでは起動せず、本人が「やってみる」を選ぶと起動します。ストレス値に応じたゲーム選択ルールは、ゲームの内容が決まった後に追加する場所を `interaction_manager.py` の `submit_survey()` にまとめています。

## 保存される記録

`data/<session_id>/session.json` に、モード、目的地、測定指標、アンケート回答、参加・辞退、ゲーム結果、終了状態を保存します。表情からの指標と本人の回答は別項目です。ブラウザへこの保存フォルダーは配信しません。再起動後に以前の移動を自動再開する処理はありません。

## 検証

```bash
python3 -m unittest discover -s tests -v
```

移動・測定は模擬またはテスト用の応答で確認します。本物のPiへの走行指令、カメラ撮影、モデルのインストールはテストから行いません。

ブラウザでもアンケート→参加→ゲーム終了、アンケート→辞退、中止を確認。幅375px、横向き、文字拡大、動きを減らす設定で横はみ出しとJavaScriptエラーがないことを確認しました。画面と検証結果は `tests/ui-evidence/` にあります。

最終の自動テストは22件成功しました。
