/******************************************************************************
 * @file    STC3100.h
 * @brief   Donanımdan bağımsız STC3100 batarya izleme sürücüsü.
 * @details Bu dosya yalnızca STC3100 entegresinin register seviyesindeki
 *          işlemlerini tanımlar. I2C yazma, I2C okuma ve gecikme fonksiyonları
 *          stc3100_io_t yapısı üzerinden dışarıdan verilir. Böylece aynı
 *          sürücü STM32, Arduino, Raspberry Pi, Nuvoton, FPGA tabanlı soft-core
 *          sistemler veya başka platformlarda platform fonksiyonları
 *          değiştirilerek kullanılabilir.
 *
 *
 * @author  Hakan Aygün
 * @date    2026
 * @version 1.0
 ******************************************************************************/

#ifndef INC_STC3100_H_
#define INC_STC3100_H_

//===============================================================================
//                                  INCLUDES
//===============================================================================
#include <stdint.h>
#include <stdbool.h>

//===============================================================================
//                                 DEFINITIONS
//===============================================================================
#define STC3100_REG_MODE              ((uint8_t)0x00U)
#define STC3100_REG_CTRL              ((uint8_t)0x01U)
#define STC3100_REG_CHARGE_LOW        ((uint8_t)0x02U)
#define STC3100_REG_CHARGE_HIGH       ((uint8_t)0x03U)
#define STC3100_REG_COUNTER_LOW       ((uint8_t)0x04U)
#define STC3100_REG_COUNTER_HIGH      ((uint8_t)0x05U)
#define STC3100_REG_CURRENT_LOW       ((uint8_t)0x06U)
#define STC3100_REG_CURRENT_HIGH      ((uint8_t)0x07U)
#define STC3100_REG_VOLTAGE_LOW       ((uint8_t)0x08U)
#define STC3100_REG_VOLTAGE_HIGH      ((uint8_t)0x09U)
#define STC3100_REG_TEMPERATURE_LOW   ((uint8_t)0x0AU)
#define STC3100_REG_TEMPERATURE_HIGH  ((uint8_t)0x0BU)
#define STC3100_REG_ID0               ((uint8_t)0x18U)

//===============================================================================
//                              TYPE DEFINITION
//===============================================================================
typedef enum {
	STC3100_OK = 0,
	STC3100_ERROR_FAIL,
	STC3100_ERROR_INVALID_PARAM,
	STC3100_ERROR_NOT_INITIALIZED,
	STC3100_ERROR_TIMEOUT,
	STC3100_ERROR_BUSY
} stc3100_error_e;

typedef enum {
	STC3100_STATE_UNINITIALIZED = 0,
	STC3100_STATE_IDLE,
	STC3100_STATE_BUSY,
	STC3100_STATE_ERROR
} stc3100_state_e;

/*
 * Platform bağlantı yapısı.
 *
 * write_register : STC3100 register adresine 1 byte yazar.
 * read_register  : STC3100 register adresinden ardışık byte okur.
 * delay          : Milisaniye cinsinden bekleme yapar.
 *
 * Başka bir platforma geçerken değiştirilmesi gereken ana bölüm burasıdır.
 * STM32 HAL, Arduino Wire, Linux i2c-dev, Nuvoton I2C veya FPGA tarafındaki
 * özel I2C master fonksiyonları bu imzalara uyarlanarak kullanılabilir.
 */
typedef struct {
	bool (*write_register)(uint8_t reg_addr, uint8_t data);
	bool (*read_register)(uint8_t reg_addr, uint8_t *data, uint16_t len);
	void (*delay)(uint32_t ms);
} stc3100_io_t;

typedef struct {
	float voltage;      /* Volt */
	float current;      /* STC3100 akım ölçümü, uygulama katmanında Rsense ile ölçeklenir. */
	float temperature;  /* Santigrat derece */
	float charge;       /* STC3100 şarj sayacı ham ölçekli değeri */
} stc3100_data_t;

typedef struct {
	stc3100_io_t io;
	stc3100_state_e state;
	stc3100_data_t data;
	bool is_initialized;
} stc3100_handle_t;

//===============================================================================
//                             FUNCTION PROTOTYPES
//===============================================================================
stc3100_error_e stc3100_init(stc3100_handle_t *ctx, const stc3100_io_t *io);
stc3100_error_e stc3100_update_all_data(stc3100_handle_t *ctx);

#endif /* INC_STC3100_H_ */
