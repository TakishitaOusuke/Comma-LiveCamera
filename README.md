# comma four muse-services

comma four（sunnyPilot / openpilot 0.11.2、AGNOS 18.4）に、**openpilot 本体を一切改造せず**アドオンの systemd サービスとして載せる常時起動向け拡張一式。

- **Tailscale 常駐** — 車外からでも SSH で入れる（静的バイナリを `/data/muse-services` に配置、root で tailscaled を起動）
- **ライブビュー** — フロント／車内カメラの MJPEG ストリームとスナップショットを、**tailnet 内だけ**に公開
- **駐車監視** — フロントカメラのフレーム差分で動きを検知し、静止画＋メタデータをデバイス内に保存
- **バッテリー保護** — 駐車中 12.2V 以下が 3 分続いたら、本体が**自分で**電源 OFF（ネットワーク不要）。電圧は 10 分ごとにログ
- **ウォッチドッグ** — ライブビューの HTTP 応答が止まったら自動でサービスを再起動

検証環境：2020 Toyota Corolla（ZRE212）＋ comma four。作者の個人プロジェクトで、comma.ai 公式とは無関係です。

## 設計方針（バッテリーを上げない）

駐車中に起きている意味があるのはライブカメラと駐車監視だけ、という前提で守りを重ねています。

1. **本体側の自動シャットダウン（主）**：12.2V（≒充電量 50%）以下が 3 分継続したら `liveview.py` 自身が `poweroff` する。外部監視や通信に依存しない
2. **純正の枠（最終保険）**：openpilot 純正の電源管理 — 消費予算モデル 30Wh／駐車上限（`MaxTimeOffroad`、作者は 30 時間→8 時間に変更）／11.8V フロア。カメラはこの予算を速く使うだけで、総量を超えては消費できない
3. カメラは「見ている人がいる間」＋「駐車監視 ON の間」だけ動作し、視聴セッションは 30 分で自動停止
4. HTTP サーバーは tailnet IP にのみ bind する（LAN にも公開しない）

## ファイル構成

| ファイル | 役割 |
|---|---|
| `liveview.py` | 本体。HTTP サーバー／カメラ管理／駐車監視／電圧ログ／自動シャットダウン |
| `liveview-watchdog.sh` | `/status` を 45 秒ごとに確認し、3 回連続失敗で `muse-liveview` を再起動 |
| `snapshot.py` | フロントカメラの静止画を 1 枚撮る CLI（動作確認用） |
| `ensure_key.sh` | GitHub キー再取得で消えた追加 SSH 公開鍵を起動時に戻す（下記の落とし穴参照） |
| `systemd/*.service` | `muse-liveview` / `muse-liveview-watchdog` / `muse-tailscaled` |

デバイス上の配置先はすべて `/data/muse-services/` 配下。openpilot のツリーには触りません（アップデートで消えない）。

## エンドポイント（liveview、ポート 8080）

- `/` — 両カメラの視聴ページ（comma 公式風のモノクロ・フラットな UI）
- `/stream` / `/stream-driver` — MJPEG（約 3fps、半解像度）
- `/snapshot.jpg` / `/snapshot-driver.jpg` — フル解像度スナップショット
- `/events` — 駐車監視の検知イベントを日付ごとに表示（サムネイル付き、最大 200 件保持）
- `/events/<ts>/frame.jpg` / `/events/<ts>/thumb.jpg` — イベント画像とそのサムネイル
- `/events.json` / `/status.json` — イベント一覧と状態の JSON
- `/status` — 電圧・カメラ状態・駐車監視 ON/OFF（テキスト）
- `/icon-512.png` / `/apple-touch-icon.png` / `/manifest.webmanifest` — ホーム画面追加用アイコンとマニフェスト（liveview.py と同じフォルダに置く）

駐車監視の ON/OFF はトグルファイル方式：`/data/muse-services/parkwatch.enabled` が存在すれば ON。

## 導入の流れ（概略）

1. Tailscale の arm64 静的バイナリを `/data/muse-services/tailscale/` に展開（`tailscale_<version>_arm64.tgz`。`tailscale_latest` の URL は 404 になるので版数指定）
2. `sudo mount -o remount,rw /` してから systemd ユニットを `/etc/systemd/system/` に配置し `daemon-reload`（ルート FS は通常 ro。再起動で ro に戻るが、配置したファイル自体は残る）
3. `muse-tailscaled` を起動し、認証 URL で tailnet に参加させる。**Tailscale SSH は使わない**（`--ssh=false`。check mode の再認証が自動運用と相性が悪い）。tailnet 経由で通常の sshd（22 番）に入る
4. `ensure_key.sh` に自分の公開鍵を書く（必要な人だけ）
5. `muse-liveview` / `muse-liveview-watchdog` を enable、`parkwatch.enabled` を作れば駐車監視も ON
6. LTE を使う場合は openpilot の `GsmApn` パラメータにキャリアの APN を設定する（未設定だと APN が空で網に蹴られ続ける。povo は `povo.jp`）

## ハマりどころ（実体験）

- **SSH の鍵ファイルは `~/.ssh/authorized_keys` ではない**。sshd は `/data/params/d/GithubSshKeys` を読む。このファイルには**末尾の改行がない**ので、鍵を追記するとき先頭に改行を入れないと 2 つの鍵が連結して壊れ、SSH が全滅する
- **NV12 の UV オフセット**：フレームの Y 面はパディングされている（1344×760 に対して stride 1408×768 行）。`buf.uv_offset` を使わず `stride × height` で計算すると、画像の上に緑の帯が出て色がずれる
- **VisionIPC の `connect(True)` は危険**：ブロッキング接続が GIL を握ったまま待つため、ストリームが来ないとプロセスの全スレッド（HTTP の accept 含む）が凍る。必ず `connect(False)` をポーリングすること。それでも固着し得る前提でウォッチドッグを併設している
- **カメラの起こし方**：offroad では純正パラメータ `IsDriverViewEnabled` を立てると camerad が起動する。openpilot の Params は登録済みキーしか受け付けないので、独自設定はファイル方式にしている
- **車内カメラの紫色**は正常。IR カットフィルタのない IR 感度センサーなので、そういう色になる
- **panda の電圧読みは負荷中の値**：静止電圧より 0.1〜0.2V 低く出る。12.2V のラインはその前提で引いてある

## 注意

- 駐車中の常時起動は車両バッテリーを消費します。閾値と純正の枠は「上がらない」ための設計ですが、バッテリーの状態次第では絶対ではありません。利用は自己責任で
- 走行制御（openpilot 本体・panda の安全層）には一切触れていません。このアドオンが止まっても運転支援には影響しません

## ライセンス

利用している第三者ソフトウェア（openpilot、NumPy、Pillow など）のライセンスは [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) にまとめています。
