# Web 版の日本語フォント

Web 版（wasm）では OS のフォントを読めないので、`crates/viewer/web/fonts/NotoSansJP-subset.ttf` を
`crates/viewer/src/web.rs` の `include_bytes!` で wasm に埋め込んでいます。
ライセンスは SIL Open Font License 1.1（同じフォルダの `OFL.txt`。`scripts/build-web.sh` が `font-license.txt` として配信物に入れます）。

## 中身

| 項目 | 値 |
|---|---|
| 元のフォント | Noto Sans JP Regular, Version 2.004（`name` テーブルの記載。glyf 形式なので Google Fonts 配布のものと思われる） |
| 文字 | 4,200 文字: JIS X 0208 の非漢字（ギリシャ文字・キリル文字を除く）と第 1 水準漢字、ラテン文字・記号・かな・全角半角形 |
| OpenType 機能 | 元のフォントの GSUB / GPOS をすべて残す（`--layout-features='*'`、グリフ 5,341 個） |
| 大きさ | 約 1.4 MB |

最初に作ったときのコマンドは記録に残っていません。下の手順は、いまのファイルの中身から逆算したものです
（いまのファイルを下の手順でもう一度サブセット化すると、同じ文字・同じグリフ数・同じ大きさになることを確かめています）。
元のフォントから作り直すと、元にあってこのファイルに無い文字（ギリシャ文字など）が増えることがあります。

## 作り直す手順

UI に新しい文字（第 2 水準の漢字など）を使ったら作り直します。足りない文字は Web 版で豆腐（□）になります。

```sh
python3 -m venv .venv && .venv/bin/pip install fonttools
# Noto Sans JP（Google Fonts の static/NotoSansJP-Regular.ttf）を用意しておく
python3 scripts/font_chars.py > /tmp/chars.txt
.venv/bin/pyftsubset NotoSansJP-Regular.ttf --text-file=/tmp/chars.txt --layout-features='*' \
    --output-file=crates/viewer/web/fonts/NotoSansJP-subset.ttf
```

- 文字の一覧は `scripts/font_chars.py` が作ります。JIS X 0208 の 1〜8 区と 16〜47 区、いまのファイルに入っている Unicode ブロック、
  ビューアのソース（`crates/viewer/src`）とシナリオ例（`scenarios/`）に出てくる文字を合わせたものです。
- 可変フォント（`NotoSansJP[wght].ttf`）しか無いときは、先に `fonttools varLib.instancer NotoSansJP[wght].ttf wght=400 -o NotoSansJP-Regular.ttf` で太さを固定します。
- fonttools の wheel などはリポジトリに入れないでください（`.gitignore` で `*.whl` を除外しています）。
