#include "nav.hpp"
#include "bsp/irq_lock.hpp"
#include "crc16_modbus.hpp"
#include <cstddef>

Nav::Nav(const Config& config)
    : config(config) {
    config.cdc.add_rx_callback([this](const uint8_t* data, const size_t size) { callback(data, size); });
}

void Nav::set_target(const float x, const float y) {
    raw_tx.goal_valid = 1;
    raw_tx.x = x;
    raw_tx.y = y;
}

void Nav::clear_target() {
    raw_tx.goal_valid = 0;
}

void Nav::set_yaw_ecd(const float yaw_ecd) {
    raw_tx.yaw = yaw_ecd;
}

void Nav::set_fold_state(const FoldState fold_state) {
    raw_tx.fold_state = fold_state;
}

void Nav::send() {
    auto* bytes = reinterpret_cast<uint8_t*>(&raw_tx);
    raw_tx.crc = crc16_modbus(bytes, offsetof(TxFrame, crc));
    config.cdc.send(bytes, sizeof(raw_tx));
}

void Nav::update() {
    // 断联检测：加锁避免与 USB 接收中断竞争，指令复位，原始帧保留
    const IrqLock lock;
    if (callback_timer.elapsed() > config.timeout) {
        is_connect = false;
        yaw_mode = FREE_SPIN;
        vx = vy = wr = 0;
        x = y = 0;
    }
}

void Nav::callback(const uint8_t* data, const size_t size) {
    for (size_t index = 0; index < size; index++) {
        rx_fifo.push(data[index]);
        while (rx_fifo.size >= 1) {
            // 帧头不符：丢弃 1 字节重新对齐
            if (rx_fifo[0] != SOF_RX) {
                rx_fifo.pop(1);
                continue;
            }
            if (rx_fifo.size < sizeof(raw_rx))
                break;

            // CRC 不符：丢弃 1 字节，帧内出现的帧头可重新对齐
            RxFrame frame;
            auto* bytes = reinterpret_cast<uint8_t*>(&frame);
            rx_fifo.peek(bytes, sizeof(frame));
            if (crc16_modbus(bytes, offsetof(RxFrame, crc)) != frame.crc) {
                rx_fifo.pop(1);
                continue;
            }
            rx_fifo.pop(sizeof(frame));

            // 有效帧：保存原始帧并解析
            raw_rx = frame;
            yaw_mode = static_cast<YawMode>(raw_rx.yaw_mode);
            vx = raw_rx.vx;
            vy = raw_rx.vy;
            wr = raw_rx.wr;
            x = raw_rx.x;
            y = raw_rx.y;
            is_connect = true;
            callback_timer.restart();
        }
    }
}
