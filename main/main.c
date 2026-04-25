#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "STEPPER";

// Motor control structures
typedef struct
{
    gpio_num_t pin1;
    gpio_num_t pin2;
    gpio_num_t pin3;
    gpio_num_t pin4;
    float speed;
    float maxSpeed;
    float acceleration;
    int32_t currentStep;
    uint32_t lastStepTime;
} StepperMotor;

// Full step pattern
uint8_t pattern[8][4] = {
    {1, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 1},
    {1, 0, 0, 1}};

// Constants
const int stepsPerRevolution = 2048;
const int rolePerMinute = 30;

// Pin definitions
const gpio_num_t SW_pin = GPIO_NUM_5;
const gpio_num_t X_pin = GPIO_NUM_36; // ADC pin
const gpio_num_t Y_pin = GPIO_NUM_39; // ADC pin

// Calculate speed once
const float maxSpeed = stepsPerRevolution * rolePerMinute / 60.0;

// Global variables
volatile float verticalSpeed = 0;
volatile float horizontalSpeed = 0;
volatile int buttonState = 0;

// ADC handle
static adc_oneshot_unit_handle_t adc1_handle = NULL;

// Stepper motor objects
StepperMotor stepper1 = {
    .pin1 = GPIO_NUM_13,
    .pin2 = GPIO_NUM_12,
    .pin3 = GPIO_NUM_27,
    .pin4 = GPIO_NUM_33,
    .speed = 0,
    .maxSpeed = maxSpeed + 100,
    .acceleration = 200,
    .currentStep = 0,
    .lastStepTime = 0};

StepperMotor stepper2 = {
    .pin1 = GPIO_NUM_15,
    .pin2 = GPIO_NUM_32,
    .pin3 = GPIO_NUM_14,
    .pin4 = GPIO_NUM_20,
    .speed = 0,
    .maxSpeed = maxSpeed + 100,
    .acceleration = 200,
    .currentStep = 0,
    .lastStepTime = 0};

// Task handles
TaskHandle_t motorTaskHandle = NULL;
TaskHandle_t joystickTaskHandle = NULL;

// ============= Helper Functions =============

void init_stepper_pins(StepperMotor *motor)
{
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << motor->pin1) | (1ULL << motor->pin2) |
                        (1ULL << motor->pin3) | (1ULL << motor->pin4),
        .pull_down_en = 0,
        .pull_up_en = 0};
    gpio_config(&io_conf);
}

void step_motor(StepperMotor *motor)
{
    if (motor->speed > 0)
    {
        motor->currentStep++;
    }
    else if (motor->speed < 0)
    {
        motor->currentStep--;
    }

    int step = motor->currentStep % 4;

    gpio_set_level(motor->pin1, pattern[step][0]);
    gpio_set_level(motor->pin2, pattern[step][1]);
    gpio_set_level(motor->pin3, pattern[step][2]);
    gpio_set_level(motor->pin4, pattern[step][3]);
}

void run_speed(StepperMotor *motor)
{
    if (motor->speed == 0)
    {
        return;
    }

    uint32_t stepDelay = (uint32_t)(1000000.0 / fabs(motor->speed));
    uint32_t currentTime = xTaskGetTickCount() * portTICK_PERIOD_MS * 1000;

    if ((currentTime - motor->lastStepTime) >= stepDelay)
    {
        step_motor(motor);
        motor->lastStepTime = currentTime;
    }
}

// Read ADC value - ESP-IDF v6.0 API
uint16_t read_adc(adc_channel_t channel)
{
    int adc_reading = 0;

    if (adc_oneshot_read(adc1_handle, channel, &adc_reading) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read ADC");
        return 0;
    }

    return (uint16_t)adc_reading;
}

// ============= Task Functions =============

void motorControlTask(void *pvParameters)
{
    init_stepper_pins(&stepper1);
    init_stepper_pins(&stepper2);

    ESP_LOGI(TAG, "Motor control task started");

    while (1)
    {
        stepper1.speed = verticalSpeed;
        run_speed(&stepper1);

        stepper2.speed = horizontalSpeed;
        run_speed(&stepper2);

        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

void joystickReadTask(void *pvParameters)
{
    ESP_LOGI(TAG, "Joystick read task started");

    while (1)
    {
        // Read button
        buttonState = gpio_get_level(SW_pin);

        // Read X axis (ADC1_CHANNEL_0 for GPIO36, ADC1_CHANNEL_3 for GPIO39)
        uint16_t X = read_adc(ADC_CHANNEL_0);
        ESP_LOGI(TAG, "X value: %d", X);

        if (X > 3000)
        {
            verticalSpeed = maxSpeed;
            ESP_LOGI(TAG, "Moving FORWARD");
        }
        else if (X > 1000)
        {
            verticalSpeed = 0;
            ESP_LOGI(TAG, "STOPPED");
        }
        else
        {
            verticalSpeed = -maxSpeed;
            ESP_LOGI(TAG, "Moving BACKWARD");
        }

        // Read Y axis
        uint16_t Y = read_adc(ADC_CHANNEL_3);
        ESP_LOGI(TAG, "Y value: %d", Y);

        if (Y > 3000)
        {
            horizontalSpeed = maxSpeed;
            ESP_LOGI(TAG, "Moving Right");
        }
        else if (Y > 1000)
        {
            horizontalSpeed = 0;
            ESP_LOGI(TAG, "STOPPED");
        }
        else
        {
            horizontalSpeed = -maxSpeed;
            ESP_LOGI(TAG, "Moving Left");
        }

        vTaskDelay(500 / portTICK_PERIOD_MS);
    }
}

// ============= Setup =============

void setup_adc(void)
{
    // ADC1 configuration for ESP-IDF v6.0
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    if (adc_oneshot_new_unit(&init_config, &adc1_handle) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to init ADC");
        return;
    }

    // Configure channel 0 (GPIO36)
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_0, &config);

    // Configure channel 3 (GPIO39)
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_3, &config);

    ESP_LOGI(TAG, "ADC initialized");
}

void setup_gpio(void)
{
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << SW_pin),
        .pull_down_en = 0,
        .pull_up_en = 1};
    gpio_config(&io_conf);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting setup...");
    ESP_LOGI(TAG, "Max speed: %.2f steps/sec", maxSpeed);

    setup_gpio();
    setup_adc();

    xTaskCreatePinnedToCore(
        motorControlTask,
        "Motor Control",
        2048,
        NULL,
        3,
        &motorTaskHandle,
        0);

    xTaskCreatePinnedToCore(
        joystickReadTask,
        "Joystick Read",
        2048,
        NULL,
        2,
        &joystickTaskHandle,
        1);

    ESP_LOGI(TAG, "All tasks created. Motors should move continuously!");

    while (1)
    {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}