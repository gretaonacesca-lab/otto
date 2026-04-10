#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "soc/adc_channel.h"
#include "esp_system.h"
#include "esp_random.h"
#include "esp32/rom/rtc.h"

#define TAG "OTTO"
#define LED_PIN 2
#define BUZZER_PIN 25
#define ACTUATOR_PIN 14
#define ACTUATOR_PWM_CHANNEL LEDC_CHANNEL_1
#define ACTUATOR_TIMER LEDC_TIMER_1
#define ACTUATOR_MAX_DUTY ((1 << 8) - 1)
#define UART_PORT UART_NUM_0
#define UART_BAUD_RATE 115200
#define UART_TX_BUFFER_SIZE 0
#define UART_RX_BUFFER_SIZE 1024
#define UART_QUEUE_SIZE 0
#define US_PIN 19
#define US_TRIGGER_LOW_DELAY 4
#define US_TRIGGER_HIGH_DELAY 10
#define US_ROUNDTRIP_CM 58
#define ADC_CHANNEL_PIN ADC1_GPIO33_CHANNEL
#define ADC_UNIT ADC_UNIT_1
#define ADC_BITWIDTH ADC_BITWIDTH_12
#define ADC_ATTEN ADC_ATTEN_DB_12
#define MEASUREMENT_INTERVAL_MS 1000
#define QUEUE_DEPTH 8

typedef enum {
    IDLE,
    WAITING_FOR_ECHO_START,
    WAITING_FOR_ECHO_END
} state_t;

static state_t app_state = IDLE;
static int64_t measure_start = 0;
static QueueHandle_t s_raw_queue;
static QueueHandle_t s_echo_queue;
static adc_oneshot_unit_handle_t adc_handle;
static esp_timer_handle_t led_timer;
static esp_timer_handle_t adc_timer;

static void display_distance(int64_t measure_time)
{
    if (measure_time <= 0) {
        ESP_LOGW(TAG, "No distance measured");
        return;
    }
    int distance_cm = (int)(measure_time / US_ROUNDTRIP_CM);
    ESP_LOGI(TAG, "Distance: %d cm", distance_cm);
}

static void echo_task(void *arg)
{
    int64_t echo_time = 0;
    while (1) {
        if (xQueueReceive(s_echo_queue, &echo_time, portMAX_DELAY) == pdTRUE) {
            display_distance(echo_time);
        }
    }
}

static void actuator_pwm_task(void *arg)
{
    while (1) {
        uint32_t pattern = esp_random() % 4;
        switch (pattern) {
        case 0:
            // short tap
            ESP_LOGI(TAG, "ACTUATOR short tap");
            ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, (ACTUATOR_MAX_DUTY * 85) / 100);
            ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
            vTaskDelay(pdMS_TO_TICKS(15));
            break;
        case 1:
            // long tap
            ESP_LOGI(TAG, "ACTUATOR long tap");
            ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, (ACTUATOR_MAX_DUTY * 65) / 100);
            ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
            vTaskDelay(pdMS_TO_TICKS(60));
            break;
        case 2:
            // sweep
            ESP_LOGI(TAG, "ACTUATOR sweep");
            for (int duty = 20; duty <= 80; duty += 15) {
                ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, (ACTUATOR_MAX_DUTY * duty) / 100);
                ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            for (int duty = 80; duty >= 20; duty -= 15) {
                ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, (ACTUATOR_MAX_DUTY * duty) / 100);
                ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            break;
        case 3:
            // double taps
            ESP_LOGI(TAG, "ACTUATOR double taps");
            for (int i = 0; i < 2; ++i) {
                ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, (ACTUATOR_MAX_DUTY * 80) / 100);
                ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
                vTaskDelay(pdMS_TO_TICKS(18));
                ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, 0);
                ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
                vTaskDelay(pdMS_TO_TICKS(18));
            }
            break;
        }

        ledc_set_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL, 0);
        ledc_update_duty(LEDC_HIGH_SPEED_MODE, ACTUATOR_PWM_CHANNEL);
        vTaskDelay(pdMS_TO_TICKS(120 + (esp_random() % 200)));
    }
}

static void us_gpio_isr(void *arg)
{
    BaseType_t higher_prio_woken = pdFALSE;
    if (app_state == WAITING_FOR_ECHO_START) {
        measure_start = esp_timer_get_time();
        app_state = WAITING_FOR_ECHO_END;
        gpio_set_intr_type(US_PIN, GPIO_INTR_NEGEDGE);
    } else if (app_state == WAITING_FOR_ECHO_END) {
        int64_t echo_time = esp_timer_get_time() - measure_start;
        app_state = IDLE;
        gpio_set_intr_type(US_PIN, GPIO_INTR_DISABLE);
        xQueueSendFromISR(s_echo_queue, &echo_time, &higher_prio_woken);
        portYIELD_FROM_ISR(higher_prio_woken);
    }
}

static void trigger_ultrasonic(void)
{
    gpio_set_direction(US_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(US_PIN, 0);
    esp_rom_delay_us(US_TRIGGER_LOW_DELAY);
    gpio_set_level(US_PIN, 1);
    esp_rom_delay_us(US_TRIGGER_HIGH_DELAY);
    gpio_set_level(US_PIN, 0);
    gpio_set_direction(US_PIN, GPIO_MODE_INPUT);
    app_state = WAITING_FOR_ECHO_START;
    gpio_set_intr_type(US_PIN, GPIO_INTR_POSEDGE);
}

static void led_timer_callback(void *arg)
{
    static bool led_on = false;
    led_on = !led_on;
    gpio_set_level(LED_PIN, led_on);
}

static void adc_measure(void *arg)
{
    int adc_value = 0;
    if (adc_oneshot_read(adc_handle, ADC_CHANNEL_PIN, &adc_value) == ESP_OK) {
        ESP_LOGI(TAG, "ADC Value: %d", adc_value);
        xQueueSend(s_raw_queue, &adc_value, 0);
    } else {
        ESP_LOGW(TAG, "ADC read failed");
    }
}

void app_main(void)
{
    gpio_reset_pin(LED_PIN);
    gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);

    const esp_timer_create_args_t led_timer_args = {
        .callback = led_timer_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "led_timer"
    };
    esp_timer_create(&led_timer_args, &led_timer);
    esp_timer_start_periodic(led_timer, 1000000);

    ledc_timer_config_t ledc_timer_cfg = {
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = 1000,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer_cfg);

    ledc_channel_config_t ledc_channel_cfg = {
        .gpio_num = LED_PIN,
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = (25 * ((1 << 8) - 1)) / 100,
        .hpoint = 0
    };
    ledc_channel_config(&ledc_channel_cfg);
    ledc_set_duty(ledc_channel_cfg.speed_mode, ledc_channel_cfg.channel, ledc_channel_cfg.duty);
    ledc_update_duty(ledc_channel_cfg.speed_mode, ledc_channel_cfg.channel);

    ledc_timer_config_t actuator_timer_cfg = {
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .timer_num = ACTUATOR_TIMER,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = 2000,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&actuator_timer_cfg);

    ledc_channel_config_t actuator_channel_cfg = {
        .gpio_num = ACTUATOR_PIN,
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .channel = ACTUATOR_PWM_CHANNEL,
        .timer_sel = ACTUATOR_TIMER,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&actuator_channel_cfg);
    ledc_set_duty(actuator_channel_cfg.speed_mode, actuator_channel_cfg.channel, 0);
    ledc_update_duty(actuator_channel_cfg.speed_mode, actuator_channel_cfg.channel);

    xTaskCreate(actuator_pwm_task, "actuator_pwm", 2048, NULL, 5, NULL);

    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE, UART_TX_BUFFER_SIZE, UART_QUEUE_SIZE, NULL, 0);
    uart_param_config(UART_PORT, &uart_config);

    gpio_reset_pin(US_PIN);
    gpio_set_direction(US_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(US_PIN, 0);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(US_PIN, us_gpio_isr, NULL);
    gpio_intr_enable(US_PIN);

    adc_oneshot_unit_init_cfg_t adc_init_cfg = {
        .unit_id = ADC_UNIT,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
    };
    adc_oneshot_new_unit(&adc_init_cfg, &adc_handle);
    adc_oneshot_chan_cfg_t adc_chan_cfg = {
        .bitwidth = ADC_BITWIDTH,
        .atten = ADC_ATTEN,
    };
    adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_PIN, &adc_chan_cfg);

    s_raw_queue = xQueueCreate(QUEUE_DEPTH, sizeof(int));
    s_echo_queue = xQueueCreate(QUEUE_DEPTH, sizeof(int64_t));
    xTaskCreate(echo_task, "echo_task", 2048, NULL, 5, NULL);

    const esp_timer_create_args_t adc_timer_args = {
        .callback = adc_measure,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "adc_timer"
    };
    esp_timer_create(&adc_timer_args, &adc_timer);
    esp_timer_start_periodic(adc_timer, MEASUREMENT_INTERVAL_MS * 1000);

    int cnt = 0;
    char buffer[64];

    while (1) {
        trigger_ultrasonic();
        int len = snprintf(buffer, sizeof(buffer), "Hello world %d\r\n", cnt++);
        uart_write_bytes(UART_PORT, buffer, len);

        int raw_value = 0;
        if (xQueueReceive(s_raw_queue, &raw_value, pdMS_TO_TICKS(10)) == pdTRUE) {
            ESP_LOGI(TAG, "Queued ADC value: %d", raw_value);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
