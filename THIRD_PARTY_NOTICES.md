# サードパーティ ソフトウェアとライセンス

このアドオンは、以下の第三者ソフトウェアを comma デバイス上の実行環境で利用します。いずれもこのリポジトリには同梱されておらず、デバイス側にインストールされたものを使います。各ライセンスの条件はそれぞれの提供元の定めに従います。

## openpilot

- 提供元: comma.ai, Inc.（https://github.com/commaai/openpilot）
- ライセンス: **MIT License**（[licenses/MIT.txt](licenses/MIT.txt)）
- `VisionIPC` と `openpilot.common.params` を実行時に import して使います。走行制御まわりには触れていません。

## NumPy

- 提供元: NumPy Developers（https://numpy.org）
- ライセンス: **BSD 3-Clause License**（https://num.py.org のライセンス条項）

## Pillow

- 提供元: Jeffrey A. Clark and contributors（https://python-pillow.org）
- ライセンス: **HPND License**（MIT に類似したライセンス、https://pillow.readthedocs.io/en/stable/about.html#license）
