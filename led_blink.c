#include "led_blink.h"

static uint32_t last_event_time = 0;
static uint8_t blink_count = 0;
static uint8_t max_blinks = 2;
static uint8_t state = 0;  // 0: пауза, 1: блимання ON, 2: блимання OFF
static uint8_t current_receiver = 1;

void LedBlink_SetActiveReceiver(uint8_t receiver_id) {
    current_receiver = receiver_id;
    current_receiver = receiver_id;

    switch (receiver_id) {
        case 0: // Не обрано канал
            max_blinks = 1;
            break;
        case 1: // Канал 1
            max_blinks = 2;
            break;
        case 2: // Канал 2
            max_blinks = 3;
            break;
        default:
            max_blinks = 1;
            break;
    }
}

void LedBlink_Update(void) {
    uint32_t now = HAL_GetTick();

    switch (state) {
        case 0: // Пауза між серіями
            if (now - last_event_time >= 1000) { // 1 секунда
                blink_count = 0;
                state = 1;
                last_event_time = now;
                HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET); // ON
            }
            break;

        case 1: // LED ON
            if (now - last_event_time >= 100) { // 100 мс ON
                HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_SET); // OFF
                last_event_time = now;
                state = 2;
            }
            break;

        case 2: // LED OFF
            if (now - last_event_time >= 100) { // 100 мс OFF
                blink_count++;
                if (blink_count >= max_blinks) {
                    state = 0; // перехід у паузу
                    last_event_time = now;
                } else {
                    state = 1; // наступне миготіння
                    HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET); // ON
                    last_event_time = now;
                }
            }
            break;
    }
}
