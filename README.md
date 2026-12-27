# modecar-microbit
microbit for ModeCar

# ModeCar micro:bit — 試作版

この拡張は未コンパイル・未実機検証です。走行に使用しないでください。230400 bps の指定と連続受信が対象の micro:bit / MakeCode ランタイムで動くか確認が必要です。特に受信欠落、処理負荷、PWMの時間精度を検証してください。リセットやプログラム停止時のモーター停止は保証されません。ESC側のフェイルセーフや独立した電源遮断が必要です。

## IObit V2.0を使う配線例

KittenBot IObit V2.0を想定。micro:bitをエッジコネクタに挿し、IObitのUSB電源入力には独立した安定化5 Vを接続し、青い電源ボタンを入れます。下記ではLiDARをIObitの5 V出力から給電せず、同じ安定化5 V電源から分岐します。LiDARの起動時最大1 AはIObitの出力上限1 Aに達するためです。電源は起動電流にIObit側の消費を加えた余裕を持たせ、LiDAR端子で4.8〜5.2 Vを確保してください。

| 接続先 | IObit側 | 接続する線 |
|---|---|---|
LiDAR RX | P13の黄色（信号） | micro:bit TX → LiDAR RX |
| LiDAR TX | P14の黄色（信号） | LiDAR TX → micro:bit RX |
| ステアリングサーボ | P1の黄色（信号） | サーボ信号のみ |
| ESC | P2の黄色（信号） | ESC信号のみ |
| 共通GND | 黒色GND | LiDAR・サーボ電源・ESCのGNDと共通化 |

P13/P14の赤色電源ピンはLiDARに使いません。サーボの電源線は定格に合うESCのBECなどから直接供給します。ESCの受信機用3線コネクタは、信号とGNDをIObitへ、中央のBEC電源線はIObitへ接続せず絶縁します。BECをサーボの電源に使う場合は、BEC電源とGNDをサーボ側へ適切に分岐します。IObitの電源とBECのプラス同士はつながないでください。コネクタの色だけに頼らず、実物の信号・電源・GNDを確認してください。

```text
安定化5V電源 ──分岐── LiDAR VCC
           └──────── IObit USB電源入力 → 青ボタンON
電源GND ──────────── IObit GND ── LiDAR GND ── ESC/BEC GND
IObit P13 信号 ────── LiDAR RX
IObit P14 信号 ────── LiDAR TX
IObit P1 信号 ─────── ステアリングサーボ 信号
IObit P2 信号 ─────── ESC 信号
ESC BEC電源/GND ───── サーボ 電源/GND
```

開始ブロックのTXをP13、RXをP14に指定してください。P1とP2は出力設定ブロックで指定します。IObitの3列端子は一般に黄色が信号、赤色が電源、黒色がGNDですが、基板のシルク表示とテスターで確認してください。IObitのUSB電源とmicro:bitのUSBを同時につなぐ場合の電源経路は資料だけでは確認できていないため、書き込み時は車両側電源を切り、IObit USBを外してください。組み合わせるUSB電源のGND配線と逆流対策を確認してください。

購入先のページは取得できなかったため、KittenBot IObit V2.0であることを基板表示で確認してください。

## ブレイクアウトボードを使わない配線例

```text
安定化 5 V / 1 A以上 ── LiDAR VCC (4.8–5.2 V)
電源 GND ────────────── LiDAR GND ─── micro:bit GND ─── ESC GND
micro:bit P8 (TX) ───── LiDAR RX (3.3 V UART)
micro:bit P12 (RX) ──── LiDAR TX (3.3 V UART)
micro:bit P1 ────────── ステアリングサーボ信号
micro:bit P2 ────────── ESC信号
ESC/BEC または適合電源 ─ サーボ電源・GND
```

micro:bitは適切な3 V電源またはUSBで給電します。LiDARの5 VやESCのBEC出力をmicro:bitの3 V端子や信号端子に接続しないでください。BECとUSB等の複数電源を並列接続しないでください。サーボとESCの電圧・極性・3.3 V信号対応は各機器で確認します。LiDARの端子は本体のピン表示とメーカー資料で確認し、コネクタの向きや線色だけで判断しないでください。LiDARは起動時最大1 Aです。

## 区画と値

正面0番は −11.25°以上 +11.25°未満。時計回りを正とし、番号は -7〜8、各22.5°です。8は後方です。各周回中の有効距離の最小値をmmで返し、未検出・未更新・500 ms以上古い場合は0です。0は障害物がない意味ではありません。反射干渉フラグ2・3と50 mm未満は除外します。LiDARの0°を正面に向けるか、開始時に正面方向のセンサー角度を指定します。角度には機器の誤差があります。

RC出力は初期値1500 µs、指令範囲1000〜2000 µsです。最後の指令から250 ms、またはLiDARの周回更新が500 ms途絶えるとニュートラルへ戻す設計ですが、これはソフトウェアが動作している場合に限り、未実機検証です。使用者の制御プログラムは、必要な区画の値が0ならスロットルをニュートラルにし、有効でも十分な停止距離を確保する必要があります。ニュートラルが機器の停止位置であることは走行前に確認します。

## 参考資料

- [T-mini Plus データシート](https://www.ydlidar.com/Public/upload/files/2024-05-24/YDLIDAR%20T-mini%20Plus%20Data%20Sheet_V1.1%20%28240131%29.pdf)
- [T-mini Plus 開発マニュアル](https://cdn.soselectronic.com/productdata/1f/ec/c83edf83/t-mini-plus.pdf)
- [KittenBot IObit 説明書](https://kittenbot-doc-en.readthedocs.io/en/latest/shield/IObit/iobit.html)



for PXT/microbit
