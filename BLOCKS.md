# MakeCode ブロック（試作版）

新規プロジェクトの「拡張機能」から `https://github.com/Hiroyuki-Okuda/modecar-microbit#prototype` を追加し、ModeCar のブロックを使用します。既存の同名拡張がある場合は更新が必要です。

- LiDAR開始：TX P13、RX P14、正面角度0を起動時に一度指定。LiDARは先に給電してください。
- 距離：区画 -7〜8 の最近距離 mm。0は無効または未更新であり、障害物なしを示しません。
- 距離は有効：指定区画に有効な値があるかを返します。
- 周回データは新しい：500 ms以内に周回の区切りを受信したかを返します。通信欠落のない完全な周回の保証ではありません。
- RC出力設定：2つの出力ピンを指定し中立1500 µsを出力します。
- RC出力：1000〜2000 µs、1500 µs中立。250 ms以内に指令を繰り返す必要があります。LiDAR更新が500 ms途絶えると中立にする設計です。

5方向表示例（プロジェクト側のJavaScript）:

```typescript
modecar.start(SerialPin.P13, SerialPin.P14, 0)
basic.forever(function () {
    basic.clearScreen()
    for (let x = 0; x < 5; x++) {
        let distance = modecar.distance((x - 2) * 2)
        let height = 5
        if (distance > 0) height = Math.floor(Math.min(distance, 300) / 60)
        for (let y = 0; y < height; y++) led.plot(x, 4 - y)
    }
    basic.pause(100)
})
```

この表示例の無効値は最大表示であり、走行の安全判定に使えません。LiDAR受信と5方向表示は実機で変化を確認済みですが、ブロックの読み込み、PWM、通信断の挙動は未検証です。ESCとサーボは接続せず確認してください。ソフトウェア停止時のフェイルセーフは別途必要です。
