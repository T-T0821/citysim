#!/usr/bin/env python3
"""Web 版に同梱する日本語フォント（crates/viewer/web/fonts/NotoSansJP-subset.ttf）に入れる文字の一覧を作る。

使い方: font_chars.py > chars.txt
        pyftsubset NotoSansJP-Regular.ttf --text-file=chars.txt ...（docs/web-font.md）

入れる文字:
- JIS X 0208 の非漢字（1〜8 区）と第 1 水準漢字（16〜47 区）
- ASCII・ラテン文字・記号・かな・全角半角形の Unicode ブロック（いまのファイルに入っている範囲）
- ビューアのソース（crates/viewer/src）とシナリオ例（scenarios/）に出てくる文字
"""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

# Unicode のブロック（始め, 終わり）
RANGES = [
    (0x0020, 0x007E),  # ASCII
    (0x00A0, 0x017F),  # ラテン 1 補助・ラテン拡張 A
    (0x2000, 0x206F),  # 一般句読点
    (0x2100, 0x22FF),  # 文字様記号・数字の形・矢印・数学記号
    (0x2460, 0x26FF),  # 囲み英数字・罫線・ブロック・幾何学模様・その他の記号
    (0x3000, 0x30FF),  # CJK の記号と句読点・ひらがな・カタカナ
    (0xFF00, 0xFFEF),  # 半角・全角形
]


def jis_x0208(rows):
    out = set()
    for row in rows:
        for cell in range(1, 95):
            try:
                out.add(bytes([0xA0 + row, 0xA0 + cell]).decode("euc_jp"))
            except UnicodeDecodeError:
                pass  # 空き区点
    return out


def main():
    chars = jis_x0208(list(range(1, 9)) + list(range(16, 48)))
    for a, b in RANGES:
        chars.update(chr(c) for c in range(a, b + 1))
    for pattern in ["crates/viewer/src/**/*.rs", "scenarios/*.toml"]:
        for p in sorted(ROOT.glob(pattern)):
            chars.update(p.read_text(encoding="utf-8"))
    # 制御文字（改行など）は除く
    chars = sorted(c for c in chars if c >= " " and not ("\x7f" <= c < "\xa0"))
    sys.stdout.write("".join(chars) + "\n")


if __name__ == "__main__":
    main()
