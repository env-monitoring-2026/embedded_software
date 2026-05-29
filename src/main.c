#include "mik32_hal_i2c.h"
#include "stdio.h"
#include "uart_lib.h"
#include "xprintf.h"
#include "string.h" 
#include "sms_config.h"
#include "ftp_config.h"

/* ===================== КОНСТАНТЫ И НАСТРОЙКИ ===================== */
#define BME280_ADDR  0x76       // I2C-адрес датчика BME280 на шине I2C

#define UART_DEBUG    UART_0    // Интерфейс UART для отладочного вывода
#define UART_MODEM    UART_1    // Интерфейс UART для связи с модемом

#define UART1_DIVIDER 278       // Делитель частоты UART1
#define UART0_DIVIDER 3333      // Делитель частоты UART0

#define READ_BUF_SZ   512       // Размер буфера чтения UART
#define FILE_BUF_SZ   8192      // Размер буфера формирования файла

#define DEBUG  // Раскомментировать для отладки


/* ===================== СТРУКТУРЫ ===================== */
/* Структура для хранения калибровочных коэффициентов датчика BME280 */
typedef struct {
    uint16_t dig_T1; // Коэффициенты температуры
    int16_t  dig_T2;
    int16_t  dig_T3;

    uint16_t dig_P1; // Коэффициенты давления
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;

    uint8_t  dig_H1; // Коэффициенты влажности
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
} BME280_Calib;

/* Структура для хранения конфигурации SMS-сообщений */
typedef struct {
    char phone[20];
    uint8_t send_params;
    uint32_t sms_interval;
    uint8_t send_diagnostic;
} SMS_Config;


/* ===================== ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ ===================== */
I2C_HandleTypeDef hi2c0; // Дескриптор интерфейса I2C

BME280_Calib calib;      // Калибровочные коэффициенты  датчика BME280

int32_t t_fine;          // Переменная для температурной компенсации

uint32_t last_sms_time = 0; // Время последней отправки SMS (в минутах)

SMS_Config sms_config;    // Текущая конфигурация SMS



/* ===================== ПРОТОТИПЫ ФУНКЦИЙ ===================== */
/* --- Системные функции --- */
void SystemClock_Config(void);
void I2C0_Init(void);

/* --- Функции для работы с UART --- */
void uart_send_str(UART_TypeDef *uart, const char *s);
int uart_read_all_blocking(UART_TypeDef *uart,
                                  char *buf,
                                  int maxlen,
                                  uint32_t idle_limit);
int uart_wait_char(UART_TypeDef *uart, char ch, uint32_t timeout);

/* --- Функции для работы с датчиком --- */
void BME280_Read_Calib(void);
int32_t  BME280_Compensate_T(int32_t adc_T);
uint32_t BME280_Compensate_P(int32_t adc_P);
uint32_t BME280_Compensate_H(int32_t adc_H);
void bme280_init(void);
int read_bme280_sensor(int32_t *temp, uint32_t *hum, uint32_t *press);

/* --- Функции для работы с временем и интервалами --- */
int get_datetime(int *yy, int *MM, int *dd, int *hh, int *mm, int *ss);
int check_measure_interval(int current_minute, int *last_measure_minute);

/* --- Функции для работы с модемом и FTP --- */
void modem_init(void);
void ftp_init(void);
int load_sms_config(void);
void send_data_file(int yy, int MM, int dd, int hh, int mm, int ss,
                           int32_t temp, uint32_t hum, uint32_t press);
void send_sms_if_needed(int current_minute, const char *file_data,
                               int *last_sms_minute, int sms_interval_minutes);

/* --- Диагностические функции --- */
void diagnostic_routine(int yy, int MM, int dd, int hh, int mm, int ss,
                               int *iteration_counter);
void collect_diagnostic_data(char *diagnostic_sms, size_t sms_size);
void send_diagnostic_ftp(const char *diag_filename, const char *diagnostic_sms);
void send_diagnostic_sms(const char *diagnostic_sms);

/* --- Прочие вспомогательные функции --- */
void delay_ms_approx(uint32_t ms);
void set_sms_config_default(void);


/* --------------------------------------------------------------------------
 * Функция main
 *
 * Назначение:
 *   Точка входа в программу микроконтроллера.
 *   Выполняет инициализацию аппаратных модулей и интерфейсов взаимодействия с ними,
 *   а затем обеспечивает непрерывную работу системы мониторинга
 *   параметров окружающей среды.
 *
 * Описание работы:
 *   Перед входом в основной цикл производится настройка тактирования,
 *   интерфейсов связи, датчика BME280 и модема сотовой связи.
 *   В основном цикле осуществляется периодическое считывание данных
 *   температуры, влажности и атмосферного давления, их обработка
 *   и передача на удалённый сервер.
 * -------------------------------------------------------------------------- */
int main(void) {

    /* ===================== ПЕРЕМЕННЫЕ ===================== */
    char resp[READ_BUF_SZ]; // Буфер для приёма ответов модема
    last_sms_time = 0; // Время последней отправки SMS


    /* ===================== ИНИЦИАЛИЗАЦИЯ СИСТЕМЫ ===================== */
    // Конфигурация системного тактирования микроконтроллера
    SystemClock_Config();

    // Инициализация отладочного UART-интерфейса
    UART_Init(UART_DEBUG, UART0_DIVIDER,
        UART_CONTROL1_TE_M |
        UART_CONTROL1_RE_M |
        UART_CONTROL1_M_8BIT_M,
        0, 0);

    // Инициализация UART-интерфейса для связи с модемом 
    UART_Init(UART_MODEM, UART1_DIVIDER,
        UART_CONTROL1_TE_M |
        UART_CONTROL1_RE_M |
        UART_CONTROL1_M_8BIT_M,
        0, 0);

    // Инициализация интерфейса I2C для работы с датчиком
    I2C0_Init();

    /* ===================== ИНИЦИАЛИЗАЦИЯ ДАТЧИКА BME280 ===================== */
    bme280_init();

#ifdef DEBUG
    uart_send_str(UART_DEBUG, "\r\n=== FTP SEND TEST ===\r\n");
#endif

    /* ================ ИНИЦИАЛИЗАЦИЯ МОДЕМА SIM7600 ================ */
    modem_init();

    /* ================ ИНИЦИАЛИЗАЦИЯ FTP-СОЕДИНЕНИЯ ================ */
    ftp_init();
    

    /* ================ ЗАДАНИЕ КОНФИГУРАЦИИ SMS ПО УМОЛЧАНИЮ =============== */
    set_sms_config_default();


    /* ===================== ОСНОВНОЙ РАБОЧИЙ ЦИКЛ ===================== */
    while (1) {
#ifdef DEBUG
        uart_send_str(UART_DEBUG, "Main loop started!\r\n");
#endif

        UART_ClearRxFifo(UART_MODEM);
        uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 500); 

        /* ===== ПОЛУЧЕНИЕ ВРЕМЕНИ ===== */
        int yy, MM, dd, hh, mm, ss;
        if (!get_datetime(&yy, &MM, &dd, &hh, &mm, &ss)) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "ERROR: no CCLK, waiting 1 sec\r\n");
#endif
            delay_ms_approx(1000);
            continue; // Если время не удалось получить, повторить попытку
        }

        static int last_measure_minute = -1; // Номер минуты последнего измерения
        int current_minute = hh * 60 + mm; // Текущее время в минутах с начала суток

        /* ===== ПРОВЕРКА ИНТЕРВАЛА ИЗМЕРЕНИЙ ===== */
        if (!check_measure_interval(current_minute, &last_measure_minute)) {
            delay_ms_approx(500);
            continue;
        }

        /* ===== ЗАГРУЗКА КОНФИГУРАЦИИ SMS С СЕРВЕРА ===== */
        load_sms_config();

        /* ===== ЧТЕНИЕ ДАТЧИКА ===== */
        int32_t temp;
        uint32_t hum, press;
        if (!read_bme280_sensor(&temp, &hum, &press)) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "BME280 read error\r\n");
#endif
            delay_ms_approx(1000);
            continue;
        }
    
        static int last_sms_minute = -1; // Номер минуты последней отправки SMS
        int sms_interval_minutes = sms_config.sms_interval / 60; // Интервал отправки SMS в минутах
        static int iteration_counter = 0; // Счётчик итераций цикла
    

        /* ===== ФОРМИРОВАНИЕ ДАННЫХ ДЛЯ ОТПРАВКИ ===== */
        char file_data[256];
        snprintf(file_data, sizeof(file_data),
            "%04d-%02d-%02d\r\n%02d:%02d:%02d\r\n"
            "Temperature: %ld.%02ld C\r\n"
            "Humidity: %ld.%02ld %%\r\n"
            "Pressure: %ld.%02ld mmHg\r\n",
            yy, MM, dd, hh, mm, ss,
            temp / 100, labs(temp % 100),
            hum / 1024, (hum * 100 / 1024) % 100,
            (press / 256 * 75 / 100) / 100,
            (press / 256 * 75 / 100) % 100
        );

        /* ===== ОТПРАВКА ФАЙЛА ДАННЫХ НА FTP-СЕРВЕР ===== */
        send_data_file(yy, MM, dd, hh, mm, ss, temp, hum, press);

        /* ===== ОТПРАВКА ДАННЫХ В SMS (ПО НЕОБХОДИМОСТИ) ===== */
        send_sms_if_needed(current_minute, file_data, &last_sms_minute, sms_interval_minutes);

        /* ===== ПРОЦЕДУРА ДИАГНОСТИКИ (КАЖДАЯ 10-Я ИТЕРАЦИЯ) ===== */
        diagnostic_routine(yy, MM, dd, hh, mm, ss, &iteration_counter);
    }
}

/* --------------------------------------------------------------------------
 * Функция delay_ms_approx
 *
 * Назначение:
 *   Реализация программной задержки приблизительной длительности
 *   с использованием пустых машинных инструкций (busy-wait).
 *   Используется для формирования пауз между AT-командами
 *   и ожидания завершения операций периферии.
 *
 * Параметры:
 *   ms — требуемая длительность задержки в миллисекундах.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void delay_ms_approx(uint32_t ms)
{
    volatile uint32_t loops = ms * 1000U;
    while (loops--) { __asm__ volatile("nop"); }
}

/* --------------------------------------------------------------------------
 * Функция uart_send_str
 *
 * Назначение:
 *   Передача строковых данных по интерфейсу UART.
 *   Выполняет преобразование строки формата char*
 *   во внутренний буфер 16-битных значений, требуемый
 *   используемой реализацией драйвера UART.
 *
 * Параметры:
 *   uart — указатель на экземпляр UART (UART_0, UART_1 и т.п.).
 *   s    — указатель на нуль-терминированную строку для передачи.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void uart_send_str(UART_TypeDef *uart, const char *s)
{
    uint16_t tmp[256];
    size_t i = 0;
    while (s[i] && i < (sizeof(tmp)/sizeof(tmp[0]))) {
        tmp[i] = (uint16_t)(uint8_t)s[i];
        i++;
    }
    if (i) {
        UART_Write(uart, tmp, (uint32_t)i);
        UART_WaitTransmission(uart);
    }
}



/* --------------------------------------------------------------------------
 * Функция uart_read_all_blocking
 *
 * Назначение:
 *   Блокирующее считывание данных из приёмного буфера UART
 *   до наступления простоя линии связи.
 *   Используется для приёма ответов и URC-сообщений от модема.
 *
 * Параметры:
 *   uart       — указатель на экземпляр UART.
 *   buf        — буфер для сохранения принятых данных.
 *   maxlen     — максимальный размер буфера.
 *   idle_limit — количество итераций без приёма данных,
 *                после которого чтение считается завершённым.
 *
 * Возвращаемое значение:
 *   Количество фактически принятых байт.
 * -------------------------------------------------------------------------- */
int uart_read_all_blocking(UART_TypeDef *uart,
                                  char *buf,
                                  int maxlen,
                                  uint32_t idle_limit)
{
    int idx = 0;
    uint32_t idle = 0;

    while (idle < idle_limit && idx < maxlen - 1) {
        if (!UART_IsRxFifoEmpty(uart)) {
            buf[idx++] = (char)(UART_ReadByte(uart) & 0xFF);
            idle = 0;  // Сброс счётчика простоя при получении байта данных
        } else {
            idle++;
        }
    }

    buf[idx] = '\0';
    return idx;
}



/* --------------------------------------------------------------------------
 * Функция get_datetime
 *
 * Назначение:
 *   Получение текущей даты и времени от GSM/LTE-модема
 *   с использованием AT-команды AT+CCLK?.
 *   Применяется для временной маркировки результатов измерений.
 *
 * Параметры:
 *   yy — указатель на переменную года.
 *   MM — указатель на переменную месяца.
 *   dd — указатель на переменную дня.
 *   hh — указатель на переменную часов.
 *   mm — указатель на переменную минут.
 *   ss — указатель на переменную секунд.
 *
 * Возвращаемое значение:
 *   1 — дата и время успешно получены;
 *   0 — ошибка получения или некорректный ответ модема.
 * -------------------------------------------------------------------------- */
int get_datetime(
    int *yy, int *MM, int *dd,
    int *hh, int *mm, int *ss)
{
    char resp[128];

    UART_ClearRxFifo(UART_MODEM);
    uart_send_str(UART_MODEM, "AT+CCLK?\r");

    int n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 80000);
    if (n <= 0) return 0;

    /* Ожидаемый формат:
    +CCLK: "26/01/11,00:07:23+12"
    */
    char *p = strstr(resp, "+CCLK:");
    if (!p) return 0;

    p = strchr(p, '"');
    if (!p) return 0;
    p++;

    *yy = (p[0]-'0')*10 + (p[1]-'0');
    *MM = (p[3]-'0')*10 + (p[4]-'0');
    *dd = (p[6]-'0')*10 + (p[7]-'0');

    *hh = (p[9]-'0')*10  + (p[10]-'0');
    *mm = (p[12]-'0')*10 + (p[13]-'0');
    *ss = (p[15]-'0')*10 + (p[16]-'0');

    *yy += 2000;   // 26 → 2026
    return 1;
}

int uart_wait_char(UART_TypeDef *uart, char ch, uint32_t timeout)
{
    while (timeout--) {
        if (!UART_IsRxFifoEmpty(uart)) {
            if ((char)UART_ReadByte(uart) == ch)
                return 1;
        }
    }
    return 0;
}

/* --------------------------------------------------------------------------
 * Функция set_sms_config_default
 *
 * Назначение:
 *   Установка конфигурации SMS по умолчанию.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void set_sms_config_default(void)
{
    strcpy(sms_config.phone, SMS_PHONE_NUMBER); // Номер телефона для отправки SMS (по умолчанию)
    sms_config.send_params = IF_SEND_PARAMS; // Интервал отправки SMS (по умолчанию)
    sms_config.sms_interval = SMS_SEND_INTERVAL; // Настройка отправки SMS с данными (по умолчанию)
    sms_config.send_diagnostic = IF_SEND_DIAGNOSTIC; // Настройка отправки диагностических SMS (по умолчанию)
}

/* --------------------------------------------------------------------------
 * Функция load_sms_config
 *
 * Назначение:
 *   Загружает конфигурацию SMS с FTP-сервера из файла sms_config.txt
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   1 - конфигурация загружена, 0 - ошибка/файл не найден
 * -------------------------------------------------------------------------- */
int load_sms_config(void) {
    char resp[1024];
    char all_data[1024] = {0};
    int all_pos = 0;
    
    UART_ClearRxFifo(UART_MODEM);
    char ftp_path[128];
    snprintf(ftp_path, sizeof(ftp_path), 
        "AT+CFTPGET=\"devices/%s/sms_config.txt\"\r", 
        DEVICE_NAME);
    
    uart_send_str(UART_MODEM, ftp_path);

    int data_complete = 0;
    int idle_timeout = 0;

    while (!data_complete && idle_timeout < 50) {
        int n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);

        if (n > 0) {
            idle_timeout = 0;
            resp[n] = '\0';
            uart_send_str(UART_DEBUG, "RESP: ");
            uart_send_str(UART_DEBUG, resp);

            if (all_pos + n < sizeof(all_data)) {
                memcpy(all_data + all_pos, resp, n);
                all_pos += n;
            }

            if (strstr(resp, "+CFTPGET: 0")) {
                data_complete = 1;
                break;
            }
        } else {
            idle_timeout++;
        }
    }

    uart_send_str(UART_DEBUG, "ALL DATA:\r\n");
    uart_send_str(UART_DEBUG, all_data);
    uart_send_str(UART_DEBUG, "\r\n");

    char *start = strstr(all_data, "phone=");
    if (!start) {
        uart_send_str(UART_DEBUG, "phone= not found\r\n");
        return 0;
    }

    char *end = strstr(all_data, "+CFTPGET: 0");
    if (!end) {
        uart_send_str(UART_DEBUG, "+CFTPGET: 0 not found\r\n");
        return 0;
    }

    char config_content[512] = {0};
    int len = end - start;
    if (len >= 512) len = 511;
    memcpy(config_content, start, len);
    config_content[len] = '\0';

    uart_send_str(UART_DEBUG, "CONFIG: ");
    uart_send_str(UART_DEBUG, config_content);
    uart_send_str(UART_DEBUG, "\r\n");

    // Ручной парсинг
    char *ptr = config_content;
    while (*ptr) {
        char *line_end = strstr(ptr, "\r\n");
        if (!line_end) {
            line_end = strchr(ptr, '\n');
            if (!line_end) break;
        }

        int line_len = line_end - ptr;
        char line[128];
        if (line_len >= 128) line_len = 127;
        memcpy(line, ptr, line_len);
        line[line_len] = '\0';

        if (strncmp(line, "phone=", 6) == 0) {
            char *dst = sms_config.phone;
            char *src = line + 6;
            while (*src && ((*src >= '0' && *src <= '9') || *src == '+')) {
                *dst++ = *src++;
            }
            *dst = '\0';
        }
        else if (strncmp(line, "send_params=", 12) == 0) {
            sms_config.send_params = (strstr(line, "true") != NULL) ? 1 : 0;
        }
        else if (strncmp(line, "params_freq=", 12) == 0) {
            sms_config.sms_interval = atoi(line + 12);
        }
        else if (strncmp(line, "send_diagnostic=", 16) == 0) {
            sms_config.send_diagnostic = (strstr(line, "true") != NULL) ? 1 : 0;
        }

        ptr = line_end + 2;
    }
    
    uart_send_str(UART_DEBUG, "load_sms_config SUCCESS\r\n");
    return 1;
}
/* --------------------------------------------------------------------------
 * Функция modem_init
 *
 * Назначение:
 *   Инициализация и настройка GSM/LTE-модема SIM7600.
 *   Выполняет отключение эха, настройку часового пояса,
 *   перезапуск функционального блока и проверку готовности.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void modem_init(void)
{
    char resp[READ_BUF_SZ];
    int n;

    // Отключение эхо-ответов модема 
    uart_send_str(UART_MODEM, "ATE0\r");
    delay_ms_approx(300);
    
    // Разрешение автоматического обновления часового пояса 
    uart_send_str(UART_MODEM, "AT+CTZU=1\r");
    delay_ms_approx(300);

    // Разрешение получения уведомлений об изменении времени 
    uart_send_str(UART_MODEM, "AT+CTZR=1\r");
    delay_ms_approx(300);

    // Перезапуск функционального блока модема 
    uart_send_str(UART_MODEM, "AT+CFUN=1,1\r");
    delay_ms_approx(20000);  // длительная задержка для полной инициализации и регистрации

    // Отключение эхо-ответов модема после перезапуска
    uart_send_str(UART_MODEM, "ATE0\r");
    delay_ms_approx(500);

    // Очистка приёмного буфера UART
    UART_ClearRxFifo(UART_MODEM);

    // Проверка доступности модема
    uart_send_str(UART_MODEM, "AT\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << ");
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Проверка готовности SIM-карты
    uart_send_str(UART_MODEM, "AT+CPIN?\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Установка GPRS-соединения
    uart_send_str(UART_MODEM, "AT+CGATT=1\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Открытие доступа к сети
    uart_send_str(UART_MODEM, "AT+NETOPEN\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Установка текстового режима SMS
    uart_send_str(UART_MODEM, "AT+CMGF=1\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Установка стандартной GSM-кодировки 
    uart_send_str(UART_MODEM, "AT+CSCS=\"GSM\"\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);
}

/* --------------------------------------------------------------------------
 * Функция ftp_init
 *
 * Назначение:
 *   Инициализация FTP-соединения на модеме SIM7600.
 *   Выполняет настройку адреса сервера, порта, учётных данных,
 *   пассивного режима и бинарного типа передачи.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void ftp_init(void)
{
    char resp[READ_BUF_SZ];
    int n;

    // Задание адреса FTP-сервера
    char cmd_serv[64];
    snprintf(cmd_serv, sizeof(cmd_serv), "AT+CFTPSERV=\"%s\"\r", FTP_SERVER);
    uart_send_str(UART_MODEM, cmd_serv);
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << ");
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Задание порта FTP-сервера 
    char cmd_port[32];
    snprintf(cmd_port, sizeof(cmd_port), "AT+CFTPPORT=%d\r", FTP_PORT);
    uart_send_str(UART_MODEM, cmd_port);
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Задание имени пользователя FTP
    char cmd_user[64];
    snprintf(cmd_user, sizeof(cmd_user), "AT+CFTPUN=\"%s\"\r", FTP_USER);
    uart_send_str(UART_MODEM, cmd_user);
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Задание пароля FTP 
    char cmd_pass[64];
    snprintf(cmd_pass, sizeof(cmd_pass), "AT+CFTPPW=\"%s\"\r", FTP_PASS);
    uart_send_str(UART_MODEM, cmd_pass);
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);

    // Выбор пассивного режима FTP
    uart_send_str(UART_MODEM, "AT+CFTPMODE=1\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);
    
    // Установка бинарного режима передачи файлов
    uart_send_str(UART_MODEM, "AT+CFTPTYPE=I\r");
    n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
    uart_send_str(UART_DEBUG, "MODEM << "); 
    uart_send_str(UART_DEBUG, resp);
#endif
    delay_ms_approx(500);
}

/* --------------------------------------------------------------------------
 * Функция bme280_init
 *
 * Назначение:
 *   Инициализация датчика BME280: настройка передискретизации,
 *   режима измерения и конфигурации.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void bme280_init(void)
{
    // Настройка передискретизации влажности 
    uint8_t ctrl_hum[2]  = {0xF2, 0x01};
    // Настройка измерения температуры и давления, нормальный режим
    uint8_t ctrl_meas[2] = {0xF4, 0x27}; 
    // Конфигурация времени ожидания между измерениями (1000 мс)
    uint8_t config[2]    = {0xF5, 0xA0}; 

    // Запись конфигурационных регистров датчика по I2C
    HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, ctrl_hum, 2, I2C_TIMEOUT_DEFAULT);
    HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, ctrl_meas, 2, I2C_TIMEOUT_DEFAULT);
    HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, config, 2, I2C_TIMEOUT_DEFAULT);

    // Считывание калибровочных коэффициентов BME280
    BME280_Read_Calib();
}

/* --------------------------------------------------------------------------
 * Функция check_measure_interval
 *
 * Назначение:
 *   Проверка, прошло ли 5 минут с момента последнего измерения.
 *
 * Параметры:
 *   current_minute       — текущее время в минутах с начала суток.
 *   last_measure_minute  — указатель на переменную времени последнего измерения.
 *
 * Возвращаемое значение:
 *   1 — если прошло 5 минут или измерение первое;
 *   0 — если прошло меньше 5 минут.
 * -------------------------------------------------------------------------- */
int check_measure_interval(int current_minute, int *last_measure_minute)
{
    if (*last_measure_minute == -1) {
        *last_measure_minute = current_minute;
        return 1;  // Первое измерение
    }

    int diff;
    if (current_minute >= *last_measure_minute) {
        diff = current_minute - *last_measure_minute;
    } else {
        // Переход через полночь
        diff = (24 * 60 - *last_measure_minute) + current_minute;
    }

    if (diff < 5) {
        return 0;  // Прошло меньше 5 минут
    }

    *last_measure_minute = current_minute;
    return 1;
}

/* --------------------------------------------------------------------------
 * Функция read_bme280_sensor
 *
 * Назначение:
 *   Чтение сырых данных с датчика BME280 и их компенсация.
 *
 * Параметры:
 *   temp   — указатель на переменную для температуры (°C * 100).
 *   hum    — указатель на переменную для влажности (Q22.10).
 *   press  — указатель на переменную для давления (Па, Q24.8).
 *
 * Возвращаемое значение:
 *   1 — чтение успешно, 0 — ошибка.
 * -------------------------------------------------------------------------- */
int read_bme280_sensor(int32_t *temp, uint32_t *hum, uint32_t *press)
{
    uint8_t reg_data = 0xF7; // Адрес первого регистра данных датчика
    uint8_t buf[8]; // Буфер для сырых данных датчика

    // Передача адреса регистра данных для чтения по I2C
    if (HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, &reg_data, 1, I2C_TIMEOUT_DEFAULT) != HAL_OK) {
        return 0;
    }

    // Чтение 8 байт данных из датчика: давление, температура, влажность
    if (HAL_I2C_Master_Receive(&hi2c0, BME280_ADDR, buf, 8, I2C_TIMEOUT_DEFAULT) != HAL_OK) {
        return 0;
    }
    
    // Объединение байтов в 20-битные значения АЦП для давления, температуры и влажности
    int32_t adc_P = (buf[0] << 12) | (buf[1] << 4) | (buf[2] >> 4); // "Сырые" данные давления
    int32_t adc_T = (buf[3] << 12) | (buf[4] << 4) | (buf[5] >> 4); // "Сырые" данные температуры
    int32_t adc_H = (buf[6] << 8)  |  buf[7]; // "Сырые" данные влажности
    
    // Коррекция "сырых" данных с учётом калибровочных коэффициентов
    *temp  = BME280_Compensate_T(adc_T);
    *press = BME280_Compensate_P(adc_P);
    *hum   = BME280_Compensate_H(adc_H);
    
    return 1;
}


/* --------------------------------------------------------------------------
 * Функция send_data_file
 *
 * Назначение:
 *   Формирование имени файла и отправка измеренных данных
 *   на FTP-сервер с использованием AT-команды AT+CFTPPUT.
 *
 * Параметры:
 *   yy, MM, dd, hh, mm, ss — компоненты даты и времени измерения.
 *   temp   — значение температуры (умноженное на 100).
 *   hum    — значение влажности (в формате Q22.10).
 *   press  — значение давления (в паскалях, Q24.8).
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void send_data_file(int yy, int MM, int dd, int hh, int mm, int ss,
                           int32_t temp, uint32_t hum, uint32_t press)
{
    char resp[READ_BUF_SZ];
    
    /* ===== ФОРМИРОВАНИЕ ИМЕНИ ФАЙЛА ===== */
    char filename[128];
    snprintf(filename, sizeof(filename),
    "devices/%s_%04d-%02d-%02d_%02d-%02d-%02d.txt",
    DEVICE_NAME, yy, MM, dd, hh, mm, ss);

    /* ===== ФОРМИРОВАНИЕ ДАННЫХ ДЛЯ ОТПРАВКИ ===== */
    char file_data[256];
    snprintf(file_data, sizeof(file_data),
        "%04d-%02d-%02d\r\n%02d:%02d:%02d\r\n"
        "Temperature: %ld.%02ld C\r\n"
        "Humidity: %ld.%02ld %%\r\n"
        "Pressure: %ld.%02ld mmHg\r\n",
        yy, MM, dd, hh, mm, ss,
        temp / 100, labs(temp % 100),
        hum / 1024, (hum * 100 / 1024) % 100,
        (press / 256 * 75 / 100) / 100,
        (press / 256 * 75 / 100) % 100
    );

    delay_ms_approx(500);
    UART_ClearRxFifo(UART_MODEM);
    
    // Формирование строки команды AT+CFTPPUT с указанием имени файла на сервере
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+CFTPPUT=\"%s\"\r", filename);

    // Отправка команды модему для инициализации передачи файла
    uart_send_str(UART_MODEM, cmd);
    
    int got_begin = 0; // Флаг для отслеживания начала передачи файла модемом

    /* ===== ОЖИДАНИЕ ГОТОВНОСТИ МОДЕМА К ПРИЁМУ ФАЙЛА ===== */
    while (1) {
        // Считывание всех данных из UART модема
        int n1 = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);

        // Модем вернул "BEGIN" - признак готовности к приёму файла
        if (n1 > 0) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "MODEM << ");
            uart_send_str(UART_DEBUG, resp);
#endif
            if (strstr(resp, "BEGIN")) {
                got_begin = 1;
                break; // Выход из цикла ожидания
            }
            
            // Ошибка или другой статус PUT - прекращение попытки
            if (strstr(resp, "ERROR") || strstr(resp, "+CFTP: ")) {
#ifdef DEBUG
                uart_send_str(UART_DEBUG, "PUT error detected\r\n");
#endif
                break;
            }
        }
    }
    
    /* ===== ОТПРАВКА ДАННЫХ НА FTP-СЕРВЕР ПО ГОТОВНОСТИ МОДЕМА ===== */
    if (got_begin) {
        //Отправка содержимого файла на модем
        uart_send_str(UART_MODEM, file_data);

        //Отправка Ctrl+Z (0x1A) для завершения отправки
        UART_WriteByte(UART_MODEM, 0x1A);
        UART_WaitTransmission(UART_MODEM); // Ожидание окончания отправки
        
        //Чтение финального ответа модема после отправки файла
        int n = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
        uart_send_str(UART_DEBUG, "Final response:\r\n");
        uart_send_str(UART_DEBUG, resp);
#endif
        
        //Проверка успешности отправки файла
        if (strstr(resp, "+CFTPPUT: 0") || strstr(resp, "OK") || strstr(resp, "")) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "Upload SUCCESS\r\n");
#endif
        } else {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "Upload may have failed\r\n");
#endif
        }
    }
}

/* --------------------------------------------------------------------------
 * Функция send_sms_if_needed
 *
 * Назначение:
 *   Проверка необходимости отправки SMS с измеренными данными
 *   и отправка при соблюдении условий (интервал, первая отправка).
 *
 * Параметры:
 *   current_minute        — текущее время в минутах с начала суток.
 *   file_data             — указатель на строку с данными для отправки.
 *   last_sms_minute       — указатель на переменную времени последней отправки.
 *   sms_interval_minutes  — интервал отправки SMS в минутах.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void send_sms_if_needed(int current_minute, const char *file_data,
                               int *last_sms_minute, int sms_interval_minutes)
{
    int send_sms = 0; // Флаг отправки SMS: 0 — не отправлять, 1 — отправить

    //Проверка включения отправки данных в конфигурации
    if (sms_config.send_params) {

        //Первоначальная отправка, если SMS ещё не отправлялись
        if (*last_sms_minute == -1) {
            send_sms = 1;  // Первая отправка
        }
        else {
            int minutes_passed; //Количество минут, прошедших с последней отправки

            if (current_minute >= *last_sms_minute) {
                // Обычный случай — текущее время позже последней отправки
                minutes_passed = current_minute - *last_sms_minute;
            } else {
                // Переход через полночь
                minutes_passed = (current_minute - *last_sms_minute + 1440) % 1440;
            }

            //Отправка, если прошло больше или равно заданного интервала
            if (minutes_passed >= sms_interval_minutes) {
                send_sms = 1;
            }
        }
    }
    
    /* ===== ОТПРАВКА ДАННЫХ В SMS ===== */
    if (send_sms) {
        delay_ms_approx(500);
        UART_ClearRxFifo(UART_MODEM);
        
        // Формирование строки команды AT+CMGS с указанием номера телефона для отправки
        char cmd_sms[64];
        snprintf(cmd_sms, sizeof(cmd_sms), "AT+CMGS=\"%s\"\r", sms_config.phone);

        // Отправка команды модему для инициализации отправки SMS
        uart_send_str(UART_MODEM, cmd_sms);
        
        // Ожидание приглашения модема '>' для ввода текста SMS
        if (!uart_wait_char(UART_MODEM, '>', 2000)) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "ERROR: no '>' prompt for SMS\r\n"); // Ошибка — модем не готов
#endif
        } else {
            // Отправка содержимого SMS на модем
            uart_send_str(UART_MODEM, file_data);

            //Отправка Ctrl+Z (0x1A) для завершения отправки
            UART_WriteByte(UART_MODEM, 0x1A);
            UART_WaitTransmission(UART_MODEM); // Ожидание окончания отправки
        
            *last_sms_minute = current_minute; // Фиксация времени отправки SMS
        }
#ifdef DEBUG
        uart_send_str(UART_DEBUG, "\r\n=== SMS DONE ===\r\n");
#endif
    }
}

/* --------------------------------------------------------------------------
 * Функция diagnostic_routine
 *
 * Назначение:
 *   Выполнение диагностической процедуры (каждый 10-й цикл).
 *   Собирает данные о состоянии устройства (напряжение, температура,
 *   скорость UART, параметры сети), формирует диагностический файл
 *   и отправляет его на FTP-сервер и SMS.
 *
 * Параметры:
 *   yy, MM, dd, hh, mm, ss — компоненты даты и времени измерения.
 *   iteration_counter      — указатель на счётчик итераций основного цикла.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void diagnostic_routine(int yy, int MM, int dd, int hh, int mm, int ss,
                               int *iteration_counter)
{
    if ((*iteration_counter % 10 == 0 || *iteration_counter == 0)) {
    
        char diagnostic_sms[512] = "";  // Буфер для формирования диагностического SMS
        
        /* ===== СБОР ДИАГНОСТИЧЕСКИХ ДАННЫХ ===== */
        collect_diagnostic_data(diagnostic_sms, sizeof(diagnostic_sms));

        /* ===== ФОРМИРОВАНИЕ ИМЕНИ ФАЙЛА ДИАГНОСТИКИ ===== */
        char diag_filename[128];
        snprintf(diag_filename, sizeof(diag_filename),
    "devices/%s_diag_%04d-%02d-%02d_%02d-%02d-%02d.txt",
    DEVICE_NAME, yy, MM, dd, hh, mm, ss);
    
        /* ===== ОТПРАВКА ФАЙЛА ДИАГНОСТИКИ НА FTP-СЕРВЕР ===== */
        send_diagnostic_ftp(diag_filename, diagnostic_sms);

        /* ===== ОТПРАВКА ДАННЫХ ДИАГНОСТИКИ В SMS ===== */
        send_diagnostic_sms(diagnostic_sms);
    }

    (*iteration_counter)++; // Увеличение счётчика итераций на единицу
}

/* --------------------------------------------------------------------------
 * Функция collect_diagnostic_data
 *
 * Назначение:
 *   Сбор диагностических данных с модема: напряжение, температура
 *   устройства, скорость UART, параметры сети (режим, состояние, MCC,
 *   MNC, RSSI). Результаты сохраняются в строковый буфер.
 *
 * Параметры:
 *   diagnostic_sms — указатель на буфер для сохранения диагностических данных.
 *   sms_size       — размер буфера.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void collect_diagnostic_data(char *diagnostic_sms, size_t sms_size)
{
    char temp_buf[128]; // Временный буфер для отдельных строк
    char diag_resp[512]; // Буфер для приёма ответов модема
    char *p;

    /* ===== БАЗОВАЯ ПРЕДВАРИТЕЛЬНАЯ ПРОВЕРКА МОДЕМА (AT) ===== */
    UART_ClearRxFifo(UART_MODEM);
    uart_send_str(UART_MODEM, "AT\r"); // Отправка базовой команды AT
    uart_read_all_blocking(UART_MODEM, diag_resp, sizeof(diag_resp), 30000); // Чтение ответа

    delay_ms_approx(500);

    /* ===== ПРОВЕРКА НАПРЯЖЕНИЯ ПИТАНИЯ (CBC)  ===== */
    UART_ClearRxFifo(UART_MODEM);
    uart_send_str(UART_MODEM, "AT+CBC\r"); // Запрос состояния батареи
    uart_read_all_blocking(UART_MODEM, diag_resp, sizeof(diag_resp), 30000);

    p = strstr(diag_resp, "+CBC:"); // Поиск строки с напряжением
    if (p) {
        int volts_int, volts_frac;
        sscanf(p, "+CBC: %d.%dV", &volts_int, &volts_frac); // Разбор целой и дробной части
        snprintf(temp_buf, sizeof(temp_buf), "Voltage: %d.%03d V\r\n", volts_int, volts_frac);
        strncat(diagnostic_sms, temp_buf, sms_size - strlen(diagnostic_sms) - 1);
    }
    delay_ms_approx(500);

    /* ===== ПРОВЕРКА ТЕМПЕРАТУРЫ УСТРОЙСТВА (CPMUTEMP) ===== */
    UART_ClearRxFifo(UART_MODEM);
    uart_send_str(UART_MODEM, "AT+CPMUTEMP\r");
    uart_read_all_blocking(UART_MODEM, diag_resp, sizeof(diag_resp), 30000);
    
    p = strstr(diag_resp, "+CPMUTEMP:");
    if (p) {
        int temp;
        sscanf(p, "+CPMUTEMP: %d", &temp);
        snprintf(temp_buf, sizeof(temp_buf), "Device temp: %d C\r\n", temp);
        strncat(diagnostic_sms, temp_buf, sms_size - strlen(diagnostic_sms) - 1);
    }
    delay_ms_approx(500);

    /* ===== ПРОВЕРКА СКОРОСТИ ПЕРЕДАЧИ ДАННЫХ ПО UART (IPREX) ===== */
    UART_ClearRxFifo(UART_MODEM);
    uart_send_str(UART_MODEM, "AT+IPREX?\r");
    uart_read_all_blocking(UART_MODEM, diag_resp, sizeof(diag_resp), 30000);
    
    p = strstr(diag_resp, "+IPREX:");
    if (p) {
        int baud;
        sscanf(p, "+IPREX: %d", &baud);
        snprintf(temp_buf, sizeof(temp_buf), "UART: %d baud\r\n", baud);
        strncat(diagnostic_sms, temp_buf, sms_size - strlen(diagnostic_sms) - 1);
    }
    delay_ms_approx(500);

    /* ===== ПРОВЕРКА СОСТОЯНИЯ СЕТИ (CPSI) ===== */
    UART_ClearRxFifo(UART_MODEM);
    uart_send_str(UART_MODEM, "AT+CPSI?\r");
    uart_read_all_blocking(UART_MODEM, diag_resp, sizeof(diag_resp), 50000);

    p = strstr(diag_resp, "+CPSI:");
    if (p) {
        char system_mode[16];
        char operation_mode[16];
        int mcc, mnc;
        int rxlev;

        sscanf(p,
            "+CPSI: %15[^,],%15[^,],%d-%d,%*[^,],%*[^,],%*[^,],%d",
            system_mode,
            operation_mode,
            &mcc,
            &mnc,
            &rxlev);

        snprintf(temp_buf, sizeof(temp_buf),
            "Mode:%s, %s\r\nMCC:%d MNC:%d\r\nRSSI:%d dBm\r\n",
            system_mode,
            operation_mode,
            mcc,
            mnc,
            rxlev);

        strncat(diagnostic_sms, temp_buf, sms_size - strlen(diagnostic_sms) - 1);
    }

    delay_ms_approx(500);
}

/* --------------------------------------------------------------------------
 * Функция send_diagnostic_ftp
 *
 * Назначение:
 *   Отправка диагностического файла на FTP-сервер.
 *
 * Параметры:
 *   diag_filename  — указатель на строку с именем файла на сервере.
 *   diagnostic_sms — указатель на строку с диагностическими данными.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void send_diagnostic_ftp(const char *diag_filename, const char *diagnostic_sms)
{
    char resp[READ_BUF_SZ];
    
    UART_ClearRxFifo(UART_MODEM);
    delay_ms_approx(500);

    /* ===== ОТПРАВКА ФАЙЛА ДИАГНОСТИКИ НА FTP-СЕРВЕР ===== */
    // Формирование строки команды AT+CFTPPUT с указанием имени файла на сервере
    char cmd_diag[128];
    snprintf(cmd_diag, sizeof(cmd_diag), "AT+CFTPPUT=\"%s\"\r", diag_filename);
    uart_send_str(UART_MODEM, cmd_diag);
    
    int got_begin = 0; // Флаг для отслеживания начала передачи файла модемом
    int timeout = 0; // Счётчик попыток ожидания ответа "BEGIN" от модема

    while (timeout < 30 && !got_begin) {
        int n1 = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
        if (n1 > 0) {
            if (strstr(resp, "BEGIN")) {
                got_begin = 1; // Модем готов принимать данные
                break;
            }
        }
        timeout++; // Увеличение счётчика попыток
    }
    
    /* ===== ОТПРАВКА ДАННЫХ ДИАГНОСТИКИ НА FTP-СЕРВЕР ПО ГОТОВНОСТИ МОДЕМА ===== */
    if (got_begin) {
        //Отправка содержимого файла диагностики на модем
        uart_send_str(UART_MODEM, diagnostic_sms);

        //Отправка Ctrl+Z (0x1A) для завершения отправки
        UART_WriteByte(UART_MODEM, 0x1A);
        UART_WaitTransmission(UART_MODEM); //Ожидание окончания отправки
        
        //Чтение финального ответа модема после отправки файла диагностики
        int n2 = uart_read_all_blocking(UART_MODEM, resp, sizeof(resp), 30000);
#ifdef DEBUG
        uart_send_str(UART_DEBUG, "Final response:\r\n");
        uart_send_str(UART_DEBUG, resp);
#endif
        
        //Проверка успешности отправки файла диагностики
        if (strstr(resp, "+CFTPPUT: 0") || strstr(resp, "OK") || strstr(resp, "")) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "Diag upload SUCCESS\r\n");
#endif
        } else {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "Diag upload may have failed\r\n");
#endif
        }
    }

    delay_ms_approx(500);
}

/* --------------------------------------------------------------------------
 * Функция send_diagnostic_sms
 *
 * Назначение:
 *   Отправка диагностических данных в SMS-сообщении.
 *
 * Параметры:
 *   diagnostic_sms — указатель на строку с диагностическими данными.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void send_diagnostic_sms(const char *diagnostic_sms)
{
    if (sms_config.send_diagnostic && strlen(diagnostic_sms) > 0) {
        UART_ClearRxFifo(UART_MODEM);
        
        // Формирование строки команды AT+CMGS с указанием номера телефона для отправки
        char cmd_sms_diag[64];
        snprintf(cmd_sms_diag, sizeof(cmd_sms_diag), "AT+CMGS=\"%s\"\r", sms_config.phone);

        // Отправка команды модему для инициализации отправки SMS
        uart_send_str(UART_MODEM, cmd_sms_diag);
        
        // Ожидание приглашения модема '>' для ввода текста SMS
        if (!uart_wait_char(UART_MODEM, '>', 5000)) {
#ifdef DEBUG
            uart_send_str(UART_DEBUG, "ERROR: no '>' prompt for SMS\r\n"); // Ошибка — модем не готов
#endif
        } else {
            // Отправка содержимого SMS на модем
            uart_send_str(UART_MODEM, diagnostic_sms);

            //Отправка Ctrl+Z (0x1A) для завершения отправки
            UART_WriteByte(UART_MODEM, 0x1A);
            UART_WaitTransmission(UART_MODEM); //Ожидание окончания отправки

#ifdef DEBUG
            uart_send_str(UART_DEBUG, "Diagnostic SMS sent\r\n");
#endif
        }

        delay_ms_approx(2000);  
    }
}




/* ===================== ИНИЦИАЛИЗАЦИЯ I2C ===================== */
/* --------------------------------------------------------------------------
 * Функция I2C0_Init
 *
 * Назначение:
 *   Инициализация интерфейса I2C0 в режиме ведущего (Master).
 *   Используется для обмена данными с датчиком BME280.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void I2C0_Init(void)
{
    hi2c0.Instance = I2C_0;
    hi2c0.Init.Mode = HAL_I2C_MODE_MASTER;
    hi2c0.Init.DigitalFilter = I2C_DIGITALFILTER_OFF;
    hi2c0.Init.AnalogFilter = I2C_ANALOGFILTER_DISABLE;
    hi2c0.Init.AutoEnd = I2C_AUTOEND_ENABLE;

    hi2c0.Clock.PRESC  = 1;
    hi2c0.Clock.SCLDEL = 1;
    hi2c0.Clock.SDADEL = 1;
    hi2c0.Clock.SCLH   = 1;
    hi2c0.Clock.SCLL   = 1;

    if (HAL_I2C_Init(&hi2c0) != HAL_OK) {
#ifdef DEBUG
        xprintf("I2C init error\r\n");
#endif
    }
}

/* ===================== ТАКТИРОВАНИЕ ===================== */
/* --------------------------------------------------------------------------
 * Функция SystemClock_Config
 *
 * Назначение:
 *   Конфигурация и инициализация тактирования микроконтроллера MIK32.
 *   Настраивает основные источники тактовых сигналов, делители шин,
 *   а также источник тактирования RTC.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void SystemClock_Config(void)
{
    PCC_InitTypeDef PCC_OscInit = {0};

    PCC_OscInit.OscillatorEnable = PCC_OSCILLATORTYPE_ALL;
    PCC_OscInit.FreqMon.OscillatorSystem = PCC_OSCILLATORTYPE_OSC32M;
    PCC_OscInit.FreqMon.ForceOscSys = PCC_FORCE_OSC_SYS_UNFIXED;
    PCC_OscInit.FreqMon.Force32KClk = PCC_FREQ_MONITOR_SOURCE_OSC32K;
    PCC_OscInit.AHBDivider = 0;
    PCC_OscInit.APBMDivider = 0;
    PCC_OscInit.APBPDivider = 0;
    PCC_OscInit.HSI32MCalibrationValue = 128;
    PCC_OscInit.LSI32KCalibrationValue = 8;
    PCC_OscInit.RTCClockSelection = PCC_RTC_CLOCK_SOURCE_AUTO;
    PCC_OscInit.RTCClockCPUSelection = PCC_CPU_RTC_CLOCK_SOURCE_OSC32K;

    HAL_PCC_Config(&PCC_OscInit);
}
/* ===================== КАЛИБРОВКА BME280 ===================== */
/* --------------------------------------------------------------------------
 * Функция BME280_Read_Calib
 *
 * Назначение:
 *   Считывание калибровочных коэффициентов датчика BME280
 *   из его внутренней энергонезависимой памяти.
 *   Полученные коэффициенты используются для компенсации
 *   измеренных значений температуры, давления и влажности.
 *
 * Параметры:
 *   Отсутствуют.
 *
 * Возвращаемое значение:
 *   Отсутствует.
 * -------------------------------------------------------------------------- */
void BME280_Read_Calib(void)
{
    uint8_t reg;
    uint8_t buf[26];

    reg = 0x88;
    HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, &reg, 1, I2C_TIMEOUT_DEFAULT);
    HAL_I2C_Master_Receive(&hi2c0, BME280_ADDR, buf, 24, I2C_TIMEOUT_DEFAULT);

    calib.dig_T1 = (buf[1]<<8)|buf[0];
    calib.dig_T2 = (buf[3]<<8)|buf[2];
    calib.dig_T3 = (buf[5]<<8)|buf[4];

    calib.dig_P1 = (buf[7]<<8)|buf[6];
    calib.dig_P2 = (buf[9]<<8)|buf[8];
    calib.dig_P3 = (buf[11]<<8)|buf[10];
    calib.dig_P4 = (buf[13]<<8)|buf[12];
    calib.dig_P5 = (buf[15]<<8)|buf[14];
    calib.dig_P6 = (buf[17]<<8)|buf[16];
    calib.dig_P7 = (buf[19]<<8)|buf[18];
    calib.dig_P8 = (buf[21]<<8)|buf[20];
    calib.dig_P9 = (buf[23]<<8)|buf[22];

    reg = 0xA1;
    HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, &reg, 1, I2C_TIMEOUT_DEFAULT);
    HAL_I2C_Master_Receive(&hi2c0, BME280_ADDR, &calib.dig_H1, 1, I2C_TIMEOUT_DEFAULT);

    reg = 0xE1;
    HAL_I2C_Master_Transmit(&hi2c0, BME280_ADDR, &reg, 1, I2C_TIMEOUT_DEFAULT);
    HAL_I2C_Master_Receive(&hi2c0, BME280_ADDR, buf, 7, I2C_TIMEOUT_DEFAULT);

    calib.dig_H2 = (buf[1]<<8)|buf[0];
    calib.dig_H3 = buf[2];
    calib.dig_H4 = (buf[3]<<4)|(buf[4]&0x0F);
    calib.dig_H5 = (buf[5]<<4)|(buf[4]>>4);
    calib.dig_H6 = (int8_t)buf[6];
}

/* ===================== КОМПЕНСАЦИЯ ===================== */
/* --------------------------------------------------------------------------
 * Функция BME280_Compensate_T
 *
 * Назначение:
 *   Компенсация измеренного значения температуры на основе
 *   калибровочных коэффициентов датчика BME280.
 *
 * Параметры:
 *   adc_T — необработанное (сырое) значение температуры,
 *           считанное из регистров датчика.
 *
 * Возвращаемое значение:
 *   Температура в градусах Цельсия, умноженная на 100.
 * -------------------------------------------------------------------------- */
int32_t BME280_Compensate_T(int32_t adc_T)
{
    int32_t var1, var2;
    var1 = ((((adc_T>>3)-((int32_t)calib.dig_T1<<1)))*
            ((int32_t)calib.dig_T2))>>11;
    var2 = (((((adc_T>>4)-((int32_t)calib.dig_T1))*
              ((adc_T>>4)-((int32_t)calib.dig_T1)))>>12)*
            ((int32_t)calib.dig_T3))>>14;
    t_fine = var1 + var2;
    return (t_fine*5+128)>>8;
}

/* --------------------------------------------------------------------------
 * Функция BME280_Compensate_P
 *
 * Назначение:
 *   Компенсация измеренного значения атмосферного давления
 *   на основе калибровочных коэффициентов датчика BME280.
 *
 * Параметры:
 *   adc_P — необработанное (сырое) значение давления,
 *           считанное из регистров датчика.
 *
 * Возвращаемое значение:
 *   Давление в паскалях в формате Q24.8
 *   (для получения значения в Па требуется деление на 256,
 *    для перевода в мм рт. ст. — умножение на 0,75).
 * -------------------------------------------------------------------------- */
uint32_t BME280_Compensate_P(int32_t adc_P)
{
    int64_t var1, var2, p;
    var1 = (int64_t)t_fine - 128000;
    var2 = var1*var1*calib.dig_P6;
    var2 += (var1*calib.dig_P5)<<17;
    var2 += ((int64_t)calib.dig_P4)<<35;
    var1 = ((var1*var1*calib.dig_P3)>>8)+((var1*calib.dig_P2)<<12);
    var1 = (((((int64_t)1)<<47)+var1)*calib.dig_P1)>>33;

    if (var1 == 0) return 0;

    p = 1048576 - adc_P;
    p = (((p<<31)-var2)*3125)/var1;
    var1 = (calib.dig_P9*(p>>13)*(p>>13))>>25;
    var2 = (calib.dig_P8*p)>>19;
    p = ((p+var1+var2)>>8)+(((int64_t)calib.dig_P7)<<4);
    return (uint32_t)p;
}

/* --------------------------------------------------------------------------
 * Функция BME280_Compensate_H
 *
 * Назначение:
 *   Компенсация измеренного значения относительной влажности
 *   на основе калибровочных коэффициентов датчика BME280.
 *
 * Параметры:
 *   adc_H — необработанное (сырое) значение влажности,
 *           считанное из регистров датчика.
 *
 * Возвращаемое значение:
 *   Относительная влажность в формате Q22.10
 *   (для получения значения в процентах требуется деление на 1024).
 * -------------------------------------------------------------------------- */
uint32_t BME280_Compensate_H(int32_t adc_H)
{
    int32_t v;
    v = t_fine - 76800;
    v = (((((adc_H<<14)-((int32_t)calib.dig_H4<<20)-
            ((int32_t)calib.dig_H5*v))+16384)>>15)*
         (((((((v*calib.dig_H6)>>10)*
              (((v*calib.dig_H3)>>11)+32768))>>10)+2097152)*
            calib.dig_H2+8192)>>14));
    v -= (((v>>15)*(v>>15))>>7)*calib.dig_H1>>4;
    if (v < 0) v = 0;
    if (v > 419430400) v = 419430400;
    return (uint32_t)(v>>12);
}
