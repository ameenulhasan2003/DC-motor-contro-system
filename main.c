#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/adc.h"
#include "driver/ledc.h"
#include "esp_log.h"

#define TAG "MOTOR_CTRL"

/* -------- GPIO CONFIG -------- */
#define TEMP_ADC_CHANNEL ADC1_CHANNEL_6   // GPIO34
#define MOTOR_PWM_GPIO   18

/* -------- RTOS -------- */
static QueueHandle_t temp_queue;

/* -------- PWM CONFIG -------- */
#define PWM_FREQ_HZ      20000
#define PWM_TIMER        LEDC_TIMER_0
#define PWM_MODE         LEDC_LOW_SPEED_MODE
#define PWM_CHANNEL      LEDC_CHANNEL_0
#define PWM_RESOLUTION   LEDC_TIMER_10_BIT

/* ---------- Temperature Task ---------- */
void temperature_task(void *arg)
{
    int adc_raw;

    while (1) {
        adc_raw = adc1_get_raw(TEMP_ADC_CHANNEL);

        xQueueSend(temp_queue, &adc_raw, portMAX_DELAY);
        ESP_LOGI(TAG, "ADC Temp Raw: %d", adc_raw);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ---------- Motor Control Task ---------- */
void motor_task(void *arg)
{
    int adc_value;
    uint32_t duty;

    while (1) {
        if (xQueueReceive(temp_queue, &adc_value, portMAX_DELAY)) {

            /* Map ADC (0–4095) to PWM duty (0–1023) */
            duty = (adc_value * 1023) / 4095;

            ledc_set_duty(PWM_MODE, PWM_CHANNEL, duty);
            ledc_update_duty(PWM_MODE, PWM_CHANNEL);

            ESP_LOGI(TAG, "Motor PWM Duty: %lu", duty);
        }
    }
}

/* ---------- Status Task ---------- */
void status_task(void *arg)
{
    while (1) {
        ESP_LOGI(TAG, "Motor system running...");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

/* ---------- MAIN ---------- */
void app_main(void)
{
    /* ADC CONFIG */
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(TEMP_ADC_CHANNEL, ADC_ATTEN_DB_11);

    /* PWM CONFIG */
    ledc_timer_config_t pwm_timer = {
        .speed_mode       = PWM_MODE,
        .timer_num        = PWM_TIMER,
        .duty_resolution  = PWM_RESOLUTION,
        .freq_hz          = PWM_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&pwm_timer);

    ledc_channel_config_t pwm_channel = {
        .gpio_num   = MOTOR_PWM_GPIO,
        .speed_mode = PWM_MODE,
        .channel    = PWM_CHANNEL,
        .timer_sel  = PWM_TIMER,
        .duty       = 0,
        .hpoint     = 0
    };
    ledc_channel_config(&pwm_channel);

    /* Queue */
    temp_queue = xQueueCreate(5, sizeof(int));

    /* Tasks */
    xTaskCreate(temperature_task, "Temp_Task", 2048, NULL, 2, NULL);
    xTaskCreate(motor_task, "Motor_Task", 2048, NULL, 3, NULL);
    xTaskCreate(status_task, "Status_Task", 2048, NULL, 1, NULL);
}
