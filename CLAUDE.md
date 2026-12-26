# Claude 向けのルール

## プルリクエストとマージ

- `main` へは直接 push しない。変更は必ずブランチを切って PR にする。
- マージ前に手元で次を実行し、すべて通ることを確認する（CI の `.github/workflows/ci.yml` と同じ）。
  - `cargo fmt --all --check`
  - `cargo clippy --workspace --all-targets --locked`（既存の警告はまだ残っている。新しい警告は増やさない）
  - `cargo test --workspace --locked`
  - ビューアを触ったら `cargo check -p plateau-crowd-viewer --target wasm32-unknown-unknown --locked`（Web 版）
- 上が通り、PR の CI が緑になってからマージする。マージは持ち主の指示があるときだけ行う。
- 他の人の PR はマージしない。
- マージ方式は squash のみ。
- main への push で `.github/workflows/pages.yml` が Web デモ（GitHub Pages）を公開し直す。Web 版が壊れる変更は main に入れない。

## コードの構成

- crate を分ける線は「bevy・egui を使うかどうか」。
  - `plateau-gml`（読込）・`walkmap`（歩行空間・フローフィールド）・`crowd`（歩行者・シナリオ・集計）・`traffic`（車・信号）・`fetch`（データ取得）は bevy を使わない。計算と判断はここに書き、単体テストもここに付ける。
  - `cli` はヘッドレス実行と出力だけ。`viewer` は bevy の表示と egui の画面。状態を集めて上の crate を呼び、結果を画面に写すだけにする。
- viewer の中でしか使わない計算（画面の範囲、人数の上限など）は、bevy の `Res`・`Query` を受けない普通の関数に切り出してテストを付ける。
- Web 版（wasm32）にはスレッド・ファイル・ネットワークが無い。rayon は `cfg(not(target_arch = "wasm32"))` の中だけで使い（`crowd` の並列化を参照）、`fetch` はネイティブ版だけで使う。
- トレイトは、実装を本当に入れ替えるもの（テストで偽物を差すものなど）だけに使う。実装が 1 つなら普通の関数・メソッドにする。
- 1 ファイルはおよそ 800 行まで。すでに超えている `crates/viewer/src/main.rs`・`stress.rs` に大きく足すときは、画面の区切りや計算の段階で分ける。
- コメント・ドキュメント・コミットメッセージは日本語で書く。

## データとファイル

- ダウンロードした PLATEAU のデータ（`data/`）や大きなファイル、wheel（`*.whl`）などの道具はコミットしない。
- テスト用の CityGML は `scripts/extract_gml.py` で必要な範囲だけ切り出して `testdata/` に置き、README に出典（PLATEAU のサイトポリシー）を書く。
- 外部への通信は https だけにする。ダウンロードしたファイルの保存先は URL の名前をそのまま使わず、データディレクトリの外に出ないことを確かめる（`fetch` の `remote_file` / `cache_path`）。
- Web 版の UI に新しい文字（第 2 水準の漢字など）を使ったら、[docs/web-font.md](docs/web-font.md) の手順でフォントを作り直す。

## README の書き方

- README は使う人向け。「何ができて、どう操作するか」を中心に書く。
- 新しい機能は README に、コマンドの例か画面のどこで何をすればよいかを短く書く。キー操作が増えたら操作の表にも足す。URL のクエリが増えたら Web デモの表にも足す。
- 新しく書く技術的な説明（アルゴリズムやファイル形式の中身など）は docs/ 以下に書いて README からリンクする。
- ロードマップの項目が入ったら `[ ]` を `[x]` にする。一部だけ入ったら、入った所と残りを分けて書く。
