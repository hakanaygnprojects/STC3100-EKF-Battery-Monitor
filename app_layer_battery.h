/******************************************************************************
 * @file    app_layer_battery.h
 * @brief   STC3100 tabanlı EKF batarya uygulama katmanı.
 * @details Bu katman STC3100 sürücüsünü, OCV tablosunu, iç direnç modelini ve
 *          EKF SoC kestirimini bir araya getirir. Platforma özel I2C, gecikme,
 *          şarj durumu ve hata yakalama fonksiyonları app_battery_platform_t
 *          yapısı üzerinden verilir.
 *
 *          FLASH KAYITLARI VARSAYILAN OLARAK KAPALIDIR.
 *          STM32F411 / STM32F4 flash saklama özelliğini kullanmak isteyenler
 *          APP_BATTERY_ENABLE_STM32F4_FLASH makrosunu 1 yapmalıdır.
 *
 *
 * @author  Hakan Aygün
 * @date    2026
 * @version 1.0
 ******************************************************************************/

#ifndef INC_APP_LAYER_BATTERY_H_
#define INC_APP_LAYER_BATTERY_H_

//===============================================================================
//                                  INCLUDES
//===============================================================================
#include <stdint.h>
#include <stdbool.h>

//===============================================================================
//                                 DEFINITIONS
//===============================================================================
#ifndef APP_BATTERY_STC3100_I2C_ADDR
#define APP_BATTERY_STC3100_I2C_ADDR              ((uint8_t)0xE0U)
#endif

#ifndef APP_BATTERY_I2C_TIMEOUT_MS
#define APP_BATTERY_I2C_TIMEOUT_MS                100U
#endif

#ifndef APP_BATTERY_CAPACITY_MAH
#define APP_BATTERY_CAPACITY_MAH                  900.0f
#endif

#ifndef APP_BATTERY_RSENSE_MOHM
#define APP_BATTERY_RSENSE_MOHM                   10.0f
#endif

#ifndef APP_BATTERY_FULL_VOLTAGE_THRESHOLD
#define APP_BATTERY_FULL_VOLTAGE_THRESHOLD        4.15f
#endif

#ifndef APP_BATTERY_FULL_CURRENT_ABS_A
#define APP_BATTERY_FULL_CURRENT_ABS_A            0.05f
#endif

#ifndef APP_BATTERY_FULL_DEBOUNCE_COUNT
#define APP_BATTERY_FULL_DEBOUNCE_COUNT           8U
#endif

#ifndef APP_BATTERY_BOOT_SOC_TRUST_THRESHOLD
#define APP_BATTERY_BOOT_SOC_TRUST_THRESHOLD      0.05f
#endif

#ifndef APP_BATTERY_ENABLE_STM32_HAL_I2C
#define APP_BATTERY_ENABLE_STM32_HAL_I2C          1
#endif

#ifndef APP_BATTERY_ENABLE_STM32F4_FLASH
#define APP_BATTERY_ENABLE_STM32F4_FLASH          0
#endif

#ifndef APP_BATTERY_STM32_I2C_HANDLE
#define APP_BATTERY_STM32_I2C_HANDLE              hi2c1
#endif

#ifndef APP_BATTERY_STM32F4_FLASH_SECTOR
#define APP_BATTERY_STM32F4_FLASH_SECTOR          FLASH_SECTOR_7
#endif

#ifndef APP_BATTERY_STM32F4_FLASH_ADDR
#define APP_BATTERY_STM32F4_FLASH_ADDR            0x08060000U
#endif

#ifndef APP_BATTERY_STM32F4_FLASH_SIZE_BYTES
#define APP_BATTERY_STM32F4_FLASH_SIZE_BYTES      (128U * 1024U)
#endif

//===============================================================================
//                              TYPE DEFINITION
//===============================================================================
typedef enum {
	APP_BATTERY_ERROR_NONE = 0,
	APP_BATTERY_ERROR_PLATFORM_NOT_READY,
	APP_BATTERY_ERROR_STC3100_INIT,
	APP_BATTERY_ERROR_INVALID_STARTUP_READ,
	APP_BATTERY_ERROR_PROCESS_READ,
	APP_BATTERY_ERROR_FLASH_WRITE
} app_battery_error_e;

/*
 * Platform bağlantı yapısı.
 *
 * Başka bir platforma taşırken değiştirilmesi gereken asıl bölüm burasıdır.
 * Aşağıdaki fonksiyonlar STM32 HAL, Arduino Wire, Linux i2c-dev, Nuvoton I2C,
 * FPGA tarafındaki özel I2C master veya başka bir sürücüyle doldurulabilir.
 *
 * i2c_write_register    : device_addr adresindeki cihazın reg_addr register'ına
 *                         tek byte yazar.
 * i2c_read_register     : device_addr adresindeki cihazdan len byte okur.
 * delay_ms              : Milisaniye gecikme üretir.
 * is_charger_connected  : Şarj kaynağı bağlıysa true döndürür. Zorunlu değildir.
 * error_handler         : Uygulama hatasını üst katmana bildirir. Zorunlu değildir.
 */
typedef struct {
	bool (*i2c_write_register)(uint8_t device_addr, uint8_t reg_addr, uint8_t data);
	bool (*i2c_read_register)(uint8_t device_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
	void (*delay_ms)(uint32_t ms);
	bool (*is_charger_connected)(void);
	void (*error_handler)(app_battery_error_e error);
} app_battery_platform_t;

#if APP_BATTERY_ENABLE_STM32F4_FLASH
typedef struct {
	uint32_t magic;
	uint32_t soc_raw;
	uint32_t seq_num;
	uint32_t checksum;
} battery_flash_record_t;
#endif

//===============================================================================
//                             FUNCTION PROTOTYPES
//===============================================================================
bool App_Battery_Set_Platform(const app_battery_platform_t *platform);
bool App_Battery_Init_With_Platform(const app_battery_platform_t *platform);
void App_Battery_Init(void);
bool App_Battery_Process(void);
void App_Battery_Save_SoC_To_Flash(void);
bool App_Battery_Is_Initialized(void);

float App_Battery_Get_SoC(void);
float App_Battery_Get_Voltage(void);
float App_Battery_Get_Current(void);
float App_Battery_Get_Temperature(void);

#endif /* INC_APP_LAYER_BATTERY_H_ */
