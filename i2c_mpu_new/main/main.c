#include <math.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"  // Старый драйвер I2C для совместимости с API компонента
#include "mpu6050.h"          // Заголовочный файл компонента esp-idf-lib/mpu6050 v2.1.9
#include "soc/gpio_num.h"

// Лимиты для ваших ESC
#define ESC_MIN_IDLE  1150  // Минимальный газ (моторы уверенно крутятся, дрон на земле)
#define ESC_MAX       1950  // Безопасный максимум
#define CONSTRAIN(val, min, max) ((val) < (min) ? (min) : ((val) > (max) ? (max) : (val)))

static const char *TAG = "mpu6050_example";

// Структура для хранения данных датчика
static mpu6050_dev_t dev = { 0 };
static mpu6050_acceleration_t acl = {0};
static mpu6050_rotation_t gyr = {0};
float temp;
static float acl_res, gyr_res;

static float roll = 0.0f, pitch = 0.0f;   // Текущие углы
static float yaw = 0.0f;
static uint64_t last_angle_time = 0;      // Время последнего обновления


// Таймер для периодического чтения
static esp_timer_handle_t periodic_timer = NULL;

typedef struct {
    float P, I, D;
    float integral;
    float prev_error;
} pid_t;

// Глобальные PID-регуляторы
pid_t pid_rate_roll = {0.1f, 0.02f, 0.03f, 0, 0};
pid_t pid_rate_pitch = {0.1f, 0.02f, 0.03f, 0, 0};
pid_t pid_rate_yaw = {0.2f, 0.03f, 0.01f, 0, 0};
float angle_P = 4.0f; // внешний P

int motor[6] = {0};

static uint64_t last_control_time = 0;  

// ---------------------- Конфигурация пинов I2C ----------------------
#define I2C_MASTER_SCL_IO  GPIO_NUM_42
#define I2C_MASTER_SDA_IO  GPIO_NUM_41
#define I2C_MASTER_NUM     I2C_NUM_0
#define I2C_MASTER_FREQ_HZ 400000

// ---------------------------------------------------------------------------
// Инициализация I2C (старый драйвер, который ожидает компонент)
// ---------------------------------------------------------------------------
static void i2c_master_init(void)
{
    ESP_ERROR_CHECK(i2cdev_init());
}

// ---------------------------------------------------------------------------
// Инициализация MPU6050 через компонент (правильный способ для v2.1.9)
// ---------------------------------------------------------------------------
static void mpu6050_sensor_init(void)
{
    // Инициализация дескриптора устройства с указанием адреса, порта и пинов
    ESP_ERROR_CHECK(mpu6050_init_desc(&dev, MPU6050_I2C_ADDRESS_LOW, I2C_MASTER_NUM, I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO));
    ESP_LOGI(TAG, "MPU6050 descriptor initialized");

    // Проверка подключения датчика (опционально, но рекомендуется)
    esp_err_t res = i2c_dev_probe(&dev.i2c_dev, I2C_DEV_WRITE);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "MPU6050 not found, check wiring!");
        // Здесь можно добавить бесконечный цикл или перезагрузку
    } else {
        ESP_LOGI(TAG, "MPU6050 found");
    }
    
/*    mpu6050_set_dlpf_mode(&dev, MPU6050_DLPF_5);  // Максимально сглаживаем сигнал

    // 2. Задаем частоту опроса датчика
    mpu6050_set_rate(&dev, 0x04); // 1kHz / (1+4) = 200 Гц*/

    // 3. Настраиваем FIFO на сбор всех нужных данных

    // Собственно инициализация датчика (пробуждение, настройка регистров)
    ESP_ERROR_CHECK(mpu6050_init(&dev));
    vTaskDelay(pdMS_TO_TICKS(10));
    mpu6050_calibrate(&dev, &acl_res, &gyr_res);
    printf("Accel bias resolution: %.6f g/LSB\n", acl_res);
    printf("Gyro bias resolution:  %.6f dps/LSB\n", gyr_res);
    vTaskDelay(pdMS_TO_TICKS(80)); // Accumulate 80 samples in 80 ms.
    ESP_LOGI(TAG, "MPU6050 initialized successfully");
}

static void calculate_angles(float dt)
{
    // Углы из акселерометра (в радианах, потом переведём в градусы)
    float pitch_acc = atan2f(-acl.x, sqrtf(acl.y * acl.y + acl.z * acl.z)) * 180.0f / M_PI;
    
    // Использование sqrt() делает вычисление крена стабильным при сильном тангаже
    float roll_acc  = atan2f(acl.y, sqrtf(acl.x * acl.x + acl.z * acl.z)) * 180.0f / M_PI;

    // Комплементарный фильтр: 98% доверия гироскопу, 2% — акселерометру
    const float alpha = 0.98f;
    
    // ИСПРАВЛЕНИЕ ОСЕЙ ГИРОСКОПА:
    // Pitch (тангаж) += gyr.y (вращение вокруг Y)
    // Roll (крен)   += gyr.x (вращение вокруг X)
    pitch = alpha * (pitch + gyr.y * dt) + (1.0f - alpha) * pitch_acc;
    roll  = alpha * (roll  + gyr.x * dt) + (1.0f - alpha) * roll_acc;
    
    // В зависимости от физической установки датчика, возможно, потребуется 
    // сменить знак гироскопа на минус: (pitch - gyr.y * dt) или (roll - gyr.x * dt)

    float acc_magnitude = sqrtf(acl.x*acl.x + acl.y*acl.y + acl.z*acl.z);
    if (fabsf(gyr.z) < 5 && fabsf(acc_magnitude - 1.0f) < 0.03f) {
        // Не обновляем yaw – дрон не вращается
    } else {
        yaw += gyr.z * dt;   // обычное интегрирование
    }
}

// ---------------------------------------------------------------------------
// Чтение и вывод данных
// ---------------------------------------------------------------------------
static void print_data(void)
{
    // Объявляем структуры для данных, как в вашем рабочем коде
	printf("Accel (g):  X=%.3f  Y=%.3f  Z=%.3f\n",
           acl.x, acl.y, acl.z);
    printf("Gyro  (/s): X=%.3f  Y=%.3f  Z=%.3f\n",
           gyr.x, gyr.y, gyr.z);
    printf("Temperature: %.2f C\n", temp);
    printf("Angles: Roll=%.2f  Pitch=%.2f  Yaw=%.2f\n", roll, pitch, yaw);
    printf("___________________________________________________________\n");
    // Получаем данные (сырые значения уже преобразованы в физические величины)
    
}

float pid_update(pid_t *pid, float error, float dt) {
    pid->integral += error * dt;
    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;
    return pid->P * error + pid->I * pid->integral + pid->D * derivative;
}



void control_loop(float dt) {
    // Желаемые углы (например, от пульта)
    float target_roll = 0, target_pitch = 0, target_yaw = 0;
    
    // Внешний контур (P-регулятор угла)
    float rate_set_roll = angle_P * (target_roll - roll);
    float rate_set_pitch = angle_P * (target_pitch - pitch);
    float rate_set_yaw = angle_P * (target_yaw - yaw); 
    
    // Ошибки по угловой скорости
    float rate_error_roll = rate_set_roll - gyr.x;
    float rate_error_pitch = rate_set_pitch - gyr.y;
    float rate_error_yaw = rate_set_yaw - gyr.z;
    
    // ПИД внутреннего контура
    float ctrl_roll = pid_update(&pid_rate_roll, rate_error_roll, dt);
    float ctrl_pitch = pid_update(&pid_rate_pitch, rate_error_pitch, dt);
    float ctrl_yaw = pid_update(&pid_rate_yaw, rate_error_yaw, dt);
    
    // Газ от пульта (здесь для теста константа, в реальности переменная от приемника)
    // ВНИМАНИЕ: Для 3 кг дрона газ висения будет в районе 1400-1600!
    float throttle = 1100; // Если throttle <= 1100, моторы должны быть выключены
    
    if (throttle <= 1100) {
        // ДИЗАРМ (Двигатели остановлены, ПИД-интеграторы сброшены)
        pid_rate_roll.integral = 0;
        pid_rate_pitch.integral = 0;
        pid_rate_yaw.integral = 0;
        for(int i=0; i<6; i++) motor[i] = 1100; // Глушим моторы
        return;
    }

    // МИКШЕР СИММЕТРИЧНОГО ГЕКСАКОПТЕРА (HEX-X)
    // Математически точные коэффициенты плеча рычага: 0.866, 0.5 и 1.0
    // (Знаки yaw зависят от направления вращения ваших моторов. Ниже классическая схема)
    
    // Передний правый (CCW)
    motor[0] = throttle - (ctrl_pitch * 0.866f) + (ctrl_roll * 0.5f)  + ctrl_yaw; 
    // Передний левый (CW)
    motor[1] = throttle - (ctrl_pitch * 0.866f) - (ctrl_roll * 0.5f)  - ctrl_yaw; 
    // Боковой левый (CCW)
    motor[2] = throttle + (ctrl_pitch * 0.0f)   - (ctrl_roll * 1.0f)  + ctrl_yaw; 
    // Задний левый (CW)
    motor[3] = throttle + (ctrl_pitch * 0.866f) - (ctrl_roll * 0.5f)  - ctrl_yaw; 
    // Задний правый (CCW)
    motor[4] = throttle + (ctrl_pitch * 0.866f) + (ctrl_roll * 0.5f)  + ctrl_yaw; 
    // Боковой правый (CW)
    motor[5] = throttle + (ctrl_pitch * 0.0f)   + (ctrl_roll * 1.0f)  - ctrl_yaw; 

    // Защита от остановки моторов в воздухе и превышения сигнала ESC
    for(int i = 0; i < 6; i++) {
        motor[i] = CONSTRAIN(motor[i], ESC_MIN_IDLE, ESC_MAX);
    }
}

static void read_data() {
	esp_err_t ret = mpu6050_get_motion(&dev, &acl, &gyr);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read data: %s", esp_err_to_name(ret));
        return;
    }
   /* uint8_t tmp_data[12];
    uint16_t packet_count;
    
    ESP_ERROR_CHECK(mpu6050_get_fifo_count(&dev, &packet_count));*/
    
    ESP_ERROR_CHECK(mpu6050_get_temperature(&dev, &temp));
    
    uint64_t now = esp_timer_get_time();  // время в микросекундах
    if (last_angle_time == 0) {
        last_angle_time = now;
        return;
    }
    float dt = (float)(now - last_angle_time) / 1000000.0f;
    last_angle_time = now;

    calculate_angles(dt);
}

void control_task(void *arg) {
	while (1) {
		uint64_t now = esp_timer_get_time();  // время в микросекундах
	    if (last_control_time == 0) {
	        last_control_time = now;
	    	vTaskDelay(pdMS_TO_TICKS(1));
	        continue;
	    }
	    float dt = (float)(now - last_control_time) / 1000000.0f;
	    last_control_time = now;
	    control_loop(dt);
	    vTaskDelay(pdMS_TO_TICKS(10));
	}
}

// ---------------------------------------------------------------------------
// Колбек таймера (каждые 500 мс)
// ---------------------------------------------------------------------------
static void timer_callback(void *arg)
{
    print_data();
}

// ---------------------------------------------------------------------------
// Инициализация таймера
// ---------------------------------------------------------------------------
static void timer_init(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = &timer_callback,
        .name = "mpu6050_timer"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &periodic_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, 500000)); // 500 мс
}

// ---------------------------------------------------------------------------
// Точка входа
// ---------------------------------------------------------------------------
void app_main(void)
{
    ESP_LOGI(TAG, "Starting MPU6050 example with esp-idf-lib component v2.1.9");

    // 1. Настройка I2C (старый драйвер)
    i2c_master_init();

    // 2. Инициализация датчика
    mpu6050_sensor_init();

    // 3. Запуск периодического чтения
    timer_init();

    ESP_LOGI(TAG, "Setup complete. Data will be printed every 500 ms.");
    xTaskCreate(control_task, "control", 2048, NULL, 5, NULL);
    
    while (1) {
		read_data();
		vTaskDelay(pdMS_TO_TICKS(2));
	}
    
 }