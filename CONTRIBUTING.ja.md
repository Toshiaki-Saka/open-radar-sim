# open-radar-sim へのコントリビューション

ご関心ありがとうございます。本ドキュメントでは、開発環境のセットアップ、
テストの実行、変更の提出の方法を説明します。

## 行動規範

建設的に、敬意をもって議論してください。意見ではなく人を否定することがないよう
ご協力をお願いします。ハラスメントの報告はメンテナまでお願いします。

## はじめに

### 必要環境

- CMake >= 3.20
- C++20 対応コンパイラ(GCC 11以降 / Clang 14以降 / MSVC 19.30以降)
- 初回ビルド時のインターネット接続(Eigen と GoogleTest を `FetchContent` で取得)

### ビルドとテスト

```bash
git clone https://github.com/<your-account>/open-radar-sim.git
cd open-radar-sim
cmake -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
ctest --test-dir build --output-on-failure
```

CI と同等の厳格ビルド(全警告をエラーに):

```bash
cmake -B build -DRADARCORE_WARNINGS_AS_ERRORS=ON
```

## プロジェクト構成

```
include/radarcore/   公開C++ヘッダ
src/                 実装
apps/                デモ用CLI
bindings/c/          安定C ABI
bindings/python/     pybind11モジュール (-DRADARCORE_BUILD_PYTHON=ON で有効化)
tests/               GoogleTestユニットテスト
docs_en/             設計ノート (英語)
docs_ja/             設計ノート (日本語)
examples/            チュートリアル(v0.4以降で充実)
```

## 変更を提案する流れ

1. **まず Issue を立てる**(非自明な変更の場合)
2. **`main` から分岐**(例: `feat/angle-fft-v0.2`)
3. **テストを追加・更新**
4. **ローカルで全テストを実行してから PR を作成**
5. **PR は小さく保つ**

## コーディング規約

- C++ 標準: **C++20**
- インデント: スペース4つ(タブ不可)
- 命名:
  - 変数・関数・メソッド: `lower_snake_case`
  - クラス・構造体・列挙: `UpperCamelCase`
  - コンパイル時定数: `kPascalCase`
- ヘッダは `#pragma once` で自己完結
- 純粋なゲッタ等、戻り値を捨てるべきでない関数には `[[nodiscard]]`
- 公開APIは生ポインタではなく `std::span`
- 全ファイルに Apache-2.0 ライセンスヘッダを付与

## コミットメッセージ

[Conventional Commits](https://www.conventionalcommits.org/ja/) を使用:

```
<type>(<scope>): <短い要約>

<本文(任意)>
```

`type` は `feat`, `fix`, `docs`, `refactor`, `test`, `build`, `ci`, `chore` のいずれか。

## ライセンス

コントリビュートいただいたコードは Apache License 2.0 でライセンスされます
(LICENSE ファイル参照)。所属企業の権利が及ぶコードについては、企業側の同意も
ご確認ください。
