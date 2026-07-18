#ifndef NEO6M_H_
#define NEO6M_H_

#include <stdbool.h> // Добавлено для bool

// Размер буфера, достаточный для одного пакета NMEA
#define BUFFER 512

bool gps_auto_baudrate(void);

/*
 * @brief Инициализирует UART1 (GPIO 17/18) для GPS
 */
void gps_start(void);

/*
 * @brief Считывает необработанные NMEA данные во внутренний буфер.
 * Должна вызываться перед функциями парсинга.
 */
void gps_read_data(void);


bool gps_has_data(void);

/*
 * @brief Парсит широту и долготу из внутреннего буфера (из $GPGGA)
 * * @param latitude Указатель на массив char для сохранения широты
 * @param longitude Указатель на массив char для сохранения долготы
 * @return true в случае успеха, false если $GPGGA не найдено
 */
bool gps_get_lat_long(char *latitude, char *longitude);

/*
  @brief Парсит время (UTC) из внутреннего буфера (из $GPRMC)
 * * @param time_str Указатель на массив char для сохранения времени
 * @return true в случае успеха, false если $GPRMC не найдено
 */
bool gps_get_time(char *time_str);

/*
 * @brief Парсит скорость (Км/ч) и курс (градусы) из буфера
 * * @param speed_kmh Указатель на float для сохранения скорости
 * @param course_deg Указатель на float для сохранения курса
 * @return true в случае успеха, false если $GPVTG или $GPRMC не найдены
 */
bool gps_get_speed_course(float *speed_kmh, float *course_deg);


#endif // NEO6M_H_
