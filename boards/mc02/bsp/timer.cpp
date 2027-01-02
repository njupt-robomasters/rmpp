/*
 * SysTick 以处理器时钟（SystemCoreClock）向下计数。挂起位只能记住一次翻转，连续屏蔽 SysTick 必须短于一拍
 */

#include "bsp/timer.hpp"
#include "board/tick.hpp"
#include "bsp/irq_lock.hpp"
#include "stm32h7xx_hal.h"

static volatile uint64_t milliseconds = 0;

extern "C" void HAL_IncTick() {
    uwTick += uwTickFreq;
    milliseconds = milliseconds + uwTickFreq;
}

void timer_init() {
    // 与最高优先级外设同级，防止清除挂起位后、更新毫秒数前被读时钟的中断抢占
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
}

void wait_next_tick() {
    static uint32_t last_tick = HAL_GetTick();
    while (HAL_GetTick() == last_tick)
        __WFI();
    last_tick = HAL_GetTick();
}

// 调用方已关中断；采样期间发生翻转时，以翻转后的 VAL 重新定位
static uint64_t read_cycles() {
    const uint32_t period = SysTick->LOAD + 1u;
    uint64_t ms = milliseconds;
    uint32_t value = SysTick->VAL;
    if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u) {
        ms += uwTickFreq;
        value = SysTick->VAL;
    }
    // 计到 0 时已经进入新一拍，下一时钟才重装 LOAD
    return ms * (SystemCoreClock / 1000u) + (value == 0u ? 0u : period - value);
}

void Timer::delay(const float seconds) {
    uint64_t start;
    {
        const IrqLock lock;
        start = read_cycles();
    }
    const uint64_t duration = static_cast<uint64_t>(seconds * static_cast<float>(SystemCoreClock));
    while (true) {
        const IrqLock lock;
        if (read_cycles() - start >= duration)
            return;
    }
}

float Timer::elapsed() const {
    const IrqLock lock;
    return static_cast<float>(read_cycles() - last_cycles) / static_cast<float>(SystemCoreClock);
}

float Timer::restart() {
    const IrqLock lock;
    const uint64_t now = read_cycles();
    dt = static_cast<float>(now - last_cycles) / static_cast<float>(SystemCoreClock);
    last_cycles = now;
    return dt;
}
