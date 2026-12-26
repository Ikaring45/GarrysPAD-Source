# Garry’s PAD 0.1.77

iPadOS 16以降を対象にした公開テスト版です。GitHub へのサインインは不要です。Source 5198d80 の移植部分、IVP、Swift の GLua 互換ランタイム、Metal 描画を組み合わせています。

## iPadで試す

1. iPad で [リリースページ](https://github.com/Ikaring45/GarrysPAD-Source/releases/tag/0.1.77) を開きます。
2. [リリースの添付ZIP](https://github.com/Ikaring45/GarrysPAD-Source/releases/download/0.1.77/GarrysPAD-Source-5198d80-Hierarchy.swiftpm.zip) をダウンロードし、ファイルアプリで展開します。
3. `GarrysPAD-Source.swiftpm` を Swift Playgrounds で開き、実行します。初回は C++ のビルドに時間がかかります。
4. `gm_construct` か `gm_flatgrass` を選びます。車両、ラグドール、追加の反射材質などは、手元の `garrysmod` と `sourceengine` を含む親フォルダを「GarrysMod フォルダを選択」から指定します。PC のインストール先にある VPK は添付していません。
5. ローカルのアドオンを試す場合だけ「addons の Lua を実行」をオンにし、信頼できるフォルダを指定します。対象は `garrysmod/addons` 内の展開済みフォルダと非圧縮の GMAD v3 です。

## Swift Package として使う

Swift Playgrounds や Xcode のパッケージ追加で `https://github.com/Ikaring45/GarrysPAD-Source.git` を指定し、バージョンを `0.1.77` に固定します。製品は `GModApp` です。[起動コード](Example/GarrysPADApp.swift) はアプリのエントリーポイントに使用できます。Windows の Swift Package Manager で、ログインせずに取得と依存関係の解決を確認しました。

## テストの手引き

`gm_construct` の色変更室でコンソールに1行ずつ入力します。鏡の見え方を調べるときは部屋の内側から2面の交わる角を見ます。

```text
pad_brush *1 mirror
pad_brush *5 mirror
pad_brush *3 func_movelinear -40
pad_brush *1 SetParent *3
pad_brush *5 SetParent *1
pad_brush *3 Open
```

`pad_brush *5 ClearParent` で現在位置を保ったまま子を外せます。`pad_brush *3 Close` で戻します。確認後は次の順で解除します。

```text
pad_brush *5 restore
pad_brush *1 restore
pad_brush *3 restore
```

## 対応範囲

Apple SDK でのリンク、Metal の実機表示、iPad 上での入力と負荷は未確認です。多面反射では鏡を再帰描画しません。GLua、VGUI、シェーダー、衝突処理は一部互換で、全機能の移植は完了していません。Workshop の自動取得、圧縮 GMA、ネイティブ Lua バイナリには対応していません。

各コンポーネントの出典と通知は [Source](Sources/PADSourceRuntime/Private/) と [IVP](Sources/PADIVP/Private/) の中に残しています。
