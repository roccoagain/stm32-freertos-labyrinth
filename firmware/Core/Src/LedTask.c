#include "LedTask.h"

#include <stdbool.h>
#include <stdint.h>

/*
This file implements the LED feedback task and its helpers.
It reads the shared game state, maps stored drone energy to the green LED brightness with
pulse-density modulation, flashes the red LED while the disruptor is unavailable, and keeps
both LEDs updated at a fixed task period.

@roccoagain
*/

#include "GameConfig.h"
#include "GameTask.h"
#include "main.h"

osThreadId_t ledTaskHandle;

const osThreadAttr_t ledTaskAttr = {
    .name = "LedTask",
    .stack_size = 512 * 2,
    .priority = (osPriority_t)osPriorityLow,
};

#define LED_TASK_PERIOD_MS (1U)
#define LED_PDM_SCALE (256U)
#define RED_LED_FAST_FLASH_TICKS (2U)

/**
 * @brief Clamps a floating-point ratio to the inclusive range [0, 1].
 *
 * @param value Ratio candidate to clamp.
 * @return float Clamped ratio value.
 */
static float clamp_ratio(float value) {
    if (value < 0.0f) {
        return 0.0f;
    }
    if (value > 1.0f) {
        return 1.0f;
    }

    return value;
}

/**
 * @brief Converts stored drone energy to the green LED brightness scale.
 *
 * @param energy_mj Current drone energy in millijoules.
 * @return uint16_t Brightness value on the task's pulse-density modulation scale.
 */
static uint16_t led_green_brightness_from_energy(float energy_mj) {
    const float max_energy_mj = (float)g_labyrinth_default_config.drone.energy_store.max_energy_mj;
    const float energy_ratio = (max_energy_mj > 0.0f) ? clamp_ratio(energy_mj / max_energy_mj) : 0.0f;

    return (uint16_t)(energy_ratio * (float)LED_PDM_SCALE);
}

/**
 * @brief Determines whether the red warning LED should be lit on the current tick.
 *
 * @param energy_mj Current drone energy in millijoules.
 * @param disruptor_active True when the disruptor is currently active.
 * @param now_tick Current RTOS tick count.
 * @param tick_frequency_hz Kernel tick frequency in hertz.
 * @return true The red LED should be on for this task iteration.
 * @return false The red LED should be off for this task iteration.
 */
static bool led_red_warning_is_on(float energy_mj, bool disruptor_active, uint32_t now_tick, uint32_t tick_frequency_hz) {
    const float min_activation_energy_mj = (float)g_labyrinth_default_config.drone.disruptor.min_activation_energy_mj;
    const float recharge_rate_mw = (float)g_labyrinth_default_config.drone.energy_store.recharge_rate_mw;

    if (disruptor_active || (min_activation_energy_mj <= 0.0f) || (energy_mj >= min_activation_energy_mj)) {
        return false;
    }

    if (recharge_rate_mw <= 0.0f) {
        return true;
    }

    const float energy_deficit_mj = min_activation_energy_mj - energy_mj;
    const float remaining_recharge_time_s = energy_deficit_mj / recharge_rate_mw;
    const float period_ticks_f = (remaining_recharge_time_s * (float)tick_frequency_hz) / 10.0f;
    const uint32_t period_ticks = (uint32_t)(period_ticks_f + 0.5f);

    if (period_ticks <= RED_LED_FAST_FLASH_TICKS) {
        return ((now_tick / RED_LED_FAST_FLASH_TICKS) % 2U) == 0U;
    }

    return (now_tick % period_ticks) < (period_ticks / 2U);
}

/**
 * @brief RTOS task that drives the board LEDs from the current game state.
 *
 * @param args Unused RTOS task argument.
 */
void LedTask(void* args) {
    (void)args;

    uint32_t tick = osKernelGetTickCount();
    const uint32_t tick_frequency_hz = osKernelGetTickFreq();
    uint16_t green_pdm_accumulator = 0U;

    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LD4_GPIO_Port, LD4_Pin, GPIO_PIN_RESET);

    for (;;) {
        bool leds_enabled = false;
        bool disruptor_active = false;
        float energy_mj = 0.0f;

        osMutexAcquire(shared_game_state_mutex, osWaitForever);
        leds_enabled = shared_game_state.maze.initialized;
        if (leds_enabled) {
            energy_mj = shared_game_state.drone.energy_mj;
            disruptor_active = shared_game_state.drone.disruptor_active;
        }
        osMutexRelease(shared_game_state_mutex);

        if (!leds_enabled) {
            green_pdm_accumulator = 0U;
            HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LD4_GPIO_Port, LD4_Pin, GPIO_PIN_RESET);
        } else {
            const uint16_t green_brightness = led_green_brightness_from_energy(energy_mj);
            const bool red_on = led_red_warning_is_on(energy_mj, disruptor_active, tick, tick_frequency_hz);

            // Pulse-density modulation gives a usable brightness ramp without dedicated PWM hardware.
            if (green_brightness >= LED_PDM_SCALE) {
                HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
            } else {
                green_pdm_accumulator = (uint16_t)(green_pdm_accumulator + green_brightness);
                if (green_pdm_accumulator >= LED_PDM_SCALE) {
                    green_pdm_accumulator = (uint16_t)(green_pdm_accumulator - LED_PDM_SCALE);
                    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
                } else {
                    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);
                }
            }

            HAL_GPIO_WritePin(LD4_GPIO_Port, LD4_Pin, red_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }

        tick += LED_TASK_PERIOD_MS;
        osDelayUntil(tick);
    }
}
