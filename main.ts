/** T-mini Plus lidar and RC outputs. */
//% color=#267c91 icon="\uf1b9" block="ModeCar"
namespace modecar {
    let current: number[] = []
    let next: number[] = []
    let packet: number[] = []
    let expected = 0
    let started = false
    let lastScan = 0
    let offset = 0
    let steer = AnalogPin.P1
    let throttle = AnalogPin.P2
    let outputReady = false
    let lastCommand = 0
    let receiverRunning = false
    let watchdogRunning = false

    function clearBins(a: number[]) {
        for (let i = 0; i < 16; i++) a[i] = 0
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
        if (packet[2] & 1) {
            if (started) {
                for (let k = 0; k < 16; k++) current[k] = next[k]
                lastScan = input.runningTime()
            }
            clearBins(next)
            started = true
        }
        let first = (f >> 1) / 64
        let span = ((l >> 1) / 64 - first + 360) % 360
        for (let i = 0; i < n; i++) {
            let j = 10 + i * 3
            let d = (packet[j + 2] << 6) + (packet[j + 1] >> 2)
            let flag = packet[j + 1] & 3
            if (d < 50 || flag >= 2) continue
            let angle = (first + (n > 1 ? span * i / (n - 1) : 0) - offset + 720) % 360
            let bin = Math.floor((angle + 11.25) / 22.5) % 16
            if (next[bin] == 0 || d < next[bin]) next[bin] = d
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
    /** Start lidar on UART pins. 0 degrees must face forward. */
    //% blockId=modecar_start block="LiDAR開始 TX %tx RX %rx 正面角度 %front"
    //% front.defl=0
    export function start(tx: SerialPin, rx: SerialPin, front: number) {
        if (receiverRunning) return
        receiverRunning = true
        offset = (front % 360 + 360) % 360
        clearBins(current); clearBins(next)
        packet = []; expected = 0; started = false; lastScan = 0
        serial.redirect(tx, rx, BaudRate.BaudRate115200)
        serial.setBaudRate(<BaudRate>230400)
        serial.setRxBufferSize(200)
        let cmd = pins.createBuffer(2)
        cmd[0] = 0xa5; cmd[1] = 0x60
        serial.writeBuffer(cmd)
        control.inBackground(function () {
            while (true) {
                let data = serial.readBuffer(0)
                for (let i = 0; i < data.length; i++) accept(data[i])
                basic.pause(1)
            }
        })
    }
    /** Minimum distance in mm for bin -7..8, zero if invalid or stale. Positive is clockwise. */
    //% blockId=modecar_distance block="LiDAR 区画 %bin の距離 mm"
    //% bin.min=-7 bin.max=8 bin.defl=0
    export function distance(bin: number): number {
        if (bin < -7 || bin > 8 || !lastScan || input.runningTime() - lastScan > 500) return 0
        return current[(bin + 16) % 16]
    }
    /** True when a scan was received recently. */
    //% blockId=modecar_scan_fresh block="LiDARの周回データは新しい"
    export function scanFresh(): boolean {
        return lastScan > 0 && input.runningTime() - lastScan <= 500
    }
    /** True when a bin has a valid measurement. */
    //% blockId=modecar_bin_valid block="LiDAR 区画 %bin の距離は有効"
    //% bin.min=-7 bin.max=8 bin.defl=0
    export function binValid(bin: number): boolean {
        return distance(bin) > 0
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

