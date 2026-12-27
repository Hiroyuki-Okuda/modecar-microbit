enum ModeCarBinCount {
    //% block="8"
    Eight = 8,
    //% block="16"
    Sixteen = 16
}

enum ModeCarWindow {
    //% block="なし"
    Off = 0,
    //% block="1周"
    One = 1,
    //% block="2周"
    Two = 2,
    //% block="3周"
    Three = 3,
    //% block="4周"
    Four = 4
}

enum ModeCarBinValue {
    //% block="最小"
    Minimum,
    //% block="最大"
    Maximum,
    //% block="平均"
    Average
}

enum ModeCarScanRate {
    //% block="6 Hz"
    Six = 6,
    //% block="7 Hz"
    Seven = 7,
    //% block="8 Hz"
    Eight = 8,
    //% block="9 Hz"
    Nine = 9,
    //% block="10 Hz"
    Ten = 10,
    //% block="11 Hz"
    Eleven = 11,
    //% block="12 Hz"
    Twelve = 12
}

/** T-mini Plus lidar and RC outputs. */
//% color=#267c91 icon="\uf1b9" block="ModeCar"
namespace modecar {
    let current: number[] = []
    let next: number[] = []
    let packet: number[] = []
    let expected = 0
    let started = false
    let lastScan = 0
    const rateWindowSize = 8
    let turnIntervals: number[] = []
    let nextInterval = 0
    let intervalTotal = 0
    let scanStreaming = false
    const rangeMax = 12000
    let binCount = 16
    let binWidth = 22.5
    let depth = 2
    let mode = ModeCarBinValue.Minimum
    let counts: number[] = []
    let history: number[] = []
    let hits: boolean[] = []
    let valid: boolean[] = []
    let row = 0
    let saved = 0
    let steer = AnalogPin.P1
    let throttle = AnalogPin.P2
    let outputReady = false
    let lastCommand = 0
    let receiverRunning = false
    let watchdogRunning = false
    let confirmedScanRate = 0

    function clearBins() {
        for (let i = 0; i < binCount; i++) {
            next[i] = 0
            counts[i] = 0
        }
    }
    function finishScan() {
        let now = input.runningTime()
        let hasPrevious = saved > 0
        for (let i = 0; i < binCount; i++) {
            let index = row * binCount + i
            hits[index] = counts[i] > 0
            if (!hits[index]) history[index] = rangeMax
            else if (mode == ModeCarBinValue.Average) history[index] = Math.floor(next[i] / counts[i])
            else history[index] = next[i]
        }

        row = (row + 1) % depth
        saved = Math.min(saved + 1, depth)
        for (let i = 0; i < binCount; i++) {
            current[i] = rangeMax
            valid[i] = false
            for (let j = 0; j < saved; j++) {
                let index = j * binCount + i
                current[i] = Math.min(current[i], history[index])
                valid[i] = valid[i] || hits[index]
            }
        }
        if (hasPrevious) {
            let elapsed = now - lastScan
            if (elapsed > 0 && elapsed <= 500) {
                if (turnIntervals.length == rateWindowSize) {
                    intervalTotal -= turnIntervals[nextInterval]
                }
                turnIntervals[nextInterval] = elapsed
                intervalTotal += elapsed
                nextInterval = (nextInterval + 1) % rateWindowSize
            }
        }
        lastScan = now
    }
    function neutral() {
        pins.servoSetPulse(steer, 1500)
        pins.servoSetPulse(throttle, 1500)
    }
    function processPacket() {
        let n = packet[3]
        let f = packet[4] | packet[5] << 8
        let l = packet[6] | packet[7] << 8
        let check = 0x55aa ^ (packet[2] | n << 8) ^ f ^ l
        for (let i = 0; i < n; i++) {
            let j = 10 + 3 * i
            check = check ^ packet[j] ^ (packet[j + 1] | packet[j + 2] << 8)
        }
        if ((check & 0xffff) != (packet[8] | packet[9] << 8) || !(f & 1) || !(l & 1)) return
        if (saved > 0 && !scanFresh()) {
            saved = 0
            row = 0
            started = false
            lastScan = 0
            turnIntervals = []
            nextInterval = 0
            intervalTotal = 0
        }
        if (packet[2] & 1) {
            if (started) finishScan()
            clearBins()
            started = true
        }
        if (!started) return
        let first = (f >> 1) / 64
        let span = ((l >> 1) / 64 - first + 360) % 360
        for (let i = 0; i < n; i++) {
            let j = 10 + i * 3
            let d = (packet[j + 2] << 6) + (packet[j + 1] >> 2)
            let flag = packet[j + 1] & 3
            if (d < 50 || d > rangeMax || flag >= 2) continue
            let angle = first + (n > 1 ? span * i / (n - 1) : 0)
            let bin = Math.floor((angle + binWidth / 2) / binWidth) % binCount
            if (mode == ModeCarBinValue.Average) {
                next[bin] += d
            } else if (counts[bin] == 0) {
                next[bin] = d
            } else if (mode == ModeCarBinValue.Maximum) {
                next[bin] = Math.max(next[bin], d)
            } else {
                next[bin] = Math.min(next[bin], d)
            }
            counts[bin]++
        }
    }
    function accept(b: number) {
        if (packet.length == 0) {
            if (b == 0xaa) packet.push(b)
            return
        }
        if (packet.length == 1 && b != 0x55) {
            packet = []
            if (b == 0xaa) packet.push(b)
            return
        }
        packet.push(b)
        if (packet.length == 4) {
            if (packet[3] == 0 || packet[3] > 100) { packet = []; return }
            expected = 10 + packet[3] * 3
        }
        if (expected > 0 && packet.length == expected) {
            processPacket()
            packet = []
            expected = 0
        }
    }
    function sendCommand(code: number) {
        let command = pins.createBuffer(2)
        command[0] = 0xa5
        command[1] = code
        serial.writeBuffer(command)
    }

    // Configuration replies: A5 5A, four-byte single response, type 04.
    // The payload is a little-endian frequency in hundredths of a hertz.
    function readRateReply(command: number): number {
        let header = [0xa5, 0x5a, 0x04, 0, 0, 0, 0x04]
        let matched = 0
        let payloadBytes = 0
        let rate = 0
        let began = input.runningTime()
        sendCommand(command)

        while (input.runningTime() - began < 350) {
            let data = serial.readBuffer(0)
            for (let i = 0; i < data.length; i++) {
                let value = data[i]
                if (matched < header.length) {
                    if (value == header[matched]) matched++
                    else matched = value == 0xa5 ? 1 : 0
                } else {
                    rate += value * (1 << (8 * payloadBytes))
                    payloadBytes++
                    if (payloadBytes == 4) {
                        return rate >= 600 && rate <= 1200 ? rate : 0
                    }
                }
            }
            basic.pause(5)
        }
        return 0
    }

    function configureRate(scanRate: ModeCarScanRate): number {
        // A micro:bit reset can leave the LiDAR scanning.
        sendCommand(0x65)
        basic.pause(200)
        serial.readBuffer(0)

        let target = Math.constrain(scanRate, 6, 12) * 100
        let current = readRateReply(0x0d)
        for (let attempt = 0; attempt < 16 && current > 0; attempt++) {
            let difference = target - current
            if (difference == 0) return current / 100
            if (Math.abs(difference) < 10) return 0

            let command = difference > 0 ? 0x09 : 0x0a
            if (Math.abs(difference) >= 100) {
                command = difference > 0 ? 0x0b : 0x0c
            }
            let nextRate = readRateReply(command)
            if (nextRate == 0 || Math.abs(target - nextRate) >= Math.abs(difference)) return 0
            current = nextRate
        }
        return current == target ? current / 100 : 0
    }

    /** P13/P14、12 Hz、16分割、2周、Bin内の最小値で開始する。 */
    //% blockId=modecar_start_simple block="LiDAR開始" weight=100
    export function start() {
        startWithSettings(SerialPin.P13, SerialPin.P14, ModeCarBinCount.Sixteen,
            ModeCarWindow.Two, ModeCarBinValue.Minimum, ModeCarScanRate.Twelve)
    }

    /** 正面0°でLiDARを開始する。 */
    //% blockId=modecar_start_configured
    //% block="LiDAR設定して開始 TX %tx RX %rx 分割数 %bins 時間窓 %window Bin内の採用値 %value スキャン周波数 %scanRate"
    //% tx.defl=SerialPin.P13 rx.defl=SerialPin.P14
    //% bins.defl=ModeCarBinCount.Sixteen window.defl=ModeCarWindow.Two
    //% value.defl=ModeCarBinValue.Minimum scanRate.defl=ModeCarScanRate.Twelve weight=95
    export function startWithSettings(tx: SerialPin, rx: SerialPin, bins: ModeCarBinCount,
        window: ModeCarWindow, value: ModeCarBinValue, scanRate: ModeCarScanRate = ModeCarScanRate.Twelve) {
        if (receiverRunning || tx == rx) return
        receiverRunning = true
        binCount = bins == ModeCarBinCount.Eight ? 8 : 16
        binWidth = 360 / binCount
        depth = Math.constrain(Math.floor(window), 1, 4)
        mode = value
        clearBins()
        serial.redirect(tx, rx, BaudRate.BaudRate115200)
        serial.setBaudRate(<BaudRate>230400)
        serial.setRxBufferSize(200)
        confirmedScanRate = configureRate(scanRate)
        sendCommand(0x60)
        scanStreaming = true
        control.inBackground(function () {
            while (scanStreaming) {
                let data = serial.readBuffer(0)
                for (let i = 0; i < data.length; i++) accept(data[i])
                basic.pause(1)
            }
        })
    }
    /** 起動時に設定応答で確認できた周波数を返す。未確認なら0。 */
    //% blockId=modecar_confirmed_scan_rate block="LiDARの確認済み設定周波数 Hz"
    export function configuredScanRate(): number {
        return confirmedScanRate
    }

    /** 受信した周回マーカーの間隔から計算したHz。未計測・通信断は0。 */
    //% blockId=modecar_measured_scan_rate block="LiDARの実測スキャン周波数 Hz" weight=88
    export function measuredScanRate(): number {
        if (!scanStreaming || !scanFresh() || intervalTotal <= 0) return 0
        return Math.round(10000 * turnIntervals.length / intervalTotal) / 10
    }

    /** LiDAR開始の後に、設定Hzと実測Hzを順にLEDで表示する。 */
    //% blockId=modecar_show_startup_rates block="LiDARの設定Hzと実測Hzを順に表示" weight=87
    export function showStartupScanRates() {
        basic.showNumber(configuredScanRate())
        basic.pause(2000)
        basic.showNumber(measuredScanRate())
    }

    /** 測定値を保存してスキャンを停止し、USBコンソールに1回出力する。再開はリセット。 */
    //% blockId=modecar_stop_and_report_rate block="LiDARを停止して実測周波数をUSBに出力" weight=65
    export function stopAndReportScanRate() {
        if (!scanStreaming) return
        let measured = measuredScanRate()
        scanStreaming = false
        saved = 0
        lastScan = 0
        if (outputReady) neutral()
        sendCommand(0x65)
        serial.redirectToUSB()
        serial.writeValue("lidar_measured_hz", measured)
        serial.writeValue("lidar_configured_hz", confirmedScanRate)
    }

    function validBinNumber(bin: number): boolean {
        return bin > -binCount / 2 && bin <= binCount / 2 && bin == Math.floor(bin)
    }

    /** 指定Binの集計距離をmmで返す。 */
    //% blockId=modecar_distance block="LiDAR 区画 %bin の距離 mm"
    //% bin.min=-7 bin.max=8 bin.defl=0
    export function distance(bin: number): number {
        if (!validBinNumber(bin) || !scanFresh()) return 0
        return current[(bin + binCount) % binCount]
    }

    /** 500 ms以内に周回が確定したかを返す。 */
    //% blockId=modecar_scan_fresh block="LiDARの周回データは新しい"
    export function scanFresh(): boolean {
        return saved > 0 && input.runningTime() - lastScan <= 500
    }

    /** 時間窓に有効な測定点が含まれているかを返す。 */
    //% blockId=modecar_bin_valid block="LiDAR 区画 %bin に有効な測定あり"
    //% bin.min=-7 bin.max=8 bin.defl=0
    export function binValid(bin: number): boolean {
        if (!validBinNumber(bin) || !scanFresh()) return false
        return valid[(bin + binCount) % binCount]
    }

    /** 左、左前、正面、右前、右の距離を5列で表示する。 */
    //% blockId=modecar_show_five_bars block="LiDARの5方向をLEDに表示" weight=90
    export function showFiveBars() {
        for (let x = 0; x < 5; x++) {
            let mm = distance((x - 2) * (binCount / 8))
            let height = mm > 0 ? Math.floor(Math.min(mm, 300) / 60) : 5
            for (let y = 0; y < 5; y++) {
                if (4 - y < height) led.plot(x, y)
                else led.unplot(x, y)
            }
        }
    }
    /** Configure two RC outputs and start neutral. */
    //% blockId=modecar_setup_rc block="RC出力 ステアリング %steering スロットル %motor"
    export function setupRC(steering: AnalogPin, motor: AnalogPin) {
        if (outputReady) neutral()
        steer = steering; throttle = motor; outputReady = true
        neutral(); lastCommand = input.runningTime()
        if (watchdogRunning) return
        watchdogRunning = true
        control.inBackground(function () {
            while (true) {
                if (outputReady && (input.runningTime() - lastCommand > 250 || !lastScan || input.runningTime() - lastScan > 500)) neutral()
                basic.pause(50)
            }
        })
    }
    /** Set servo pulses in microseconds; refresh at least every 250 ms. */
    //% blockId=modecar_drive block="RC出力 ステアリング %steeringUs µs スロットル %throttleUs µs"
    //% steeringUs.defl=1500 throttleUs.defl=1500
    export function drive(steeringUs: number, throttleUs: number) {
        if (!outputReady) return
        if (!lastScan || input.runningTime() - lastScan > 500) { neutral(); return }
        pins.servoSetPulse(steer, Math.constrain(steeringUs, 1000, 2000))
        pins.servoSetPulse(throttle, Math.constrain(throttleUs, 1000, 2000))
        lastCommand = input.runningTime()
    }
}

