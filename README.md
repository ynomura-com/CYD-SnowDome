# CYD 用のスノードーム（Snow Globe)を表示するプログラム

<img width="569" height="359" alt="IMG_2629" src="https://github.com/user-attachments/assets/47d6872f-903c-425b-8773-43e9544cd924" />

### CYD でスノードームのような画面を表示するプログラムです。
雪が重力に従って降りてくるようになっています。

### 操作方法
`microSD` のルートにある `.jpg` / `.jpeg` / `.png` を背景に選べます(任意サイズ可)。
SD が無い/未選択のときは `include/bg_image.h` の内蔵画像を使用。
選んだ画像は記憶され、次回起動時も自動で読み込みます。
 - 画面 長押し : 背景画像の選択画面<br>
     選択画面: 画面下に表示されるボタンで選択。 画面タップでも選択可
 - 画面右下を短くタップ : 画面の明るさ切り替え
 - 画面左下を短くタップ : 雪の量を切り替え (100 / 180 / 260)

### SDカードが無い場合の背景画像の変更
好みの背景画像を用意して、`tools` にあるツール `img2header.sh` を使用ことで `include/bg_image.h` が入れ替わり、背景画像に反映することができます。
この画像変換ツールは macOS のシェルで動作します。

- 画像(PNG/JPEG/HEIC など) → 320x240 JPEG → C ヘッダ(include/bg_image.h)
- macOS 標準の sips と xxd だけで動作します(追加インストール不要)。

#### 使い方: ターミナルアプリで
```
- tools/img2header.sh 画像ファイル [出力ヘッダ] [JPEG品質 1-100]
   例) tools/img2header.sh ~/Pictures/winter.png
       tools/img2header.sh photo.jpg include/bg_image.h 80
   [JPEG品質 1-100] は、省略すると `85` 
```
- 画面(320x240)を隠すように拡大し、はみ出す部分は中央でトリミングします。

