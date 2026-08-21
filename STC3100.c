/******************************************************************************
 * @file    STC3100.c
 * @brief   STC3100 batarya izleme sürücüsü uygulaması.
 * @details STC3100 entegresinin başlatılması, ardışık veri okunması ve ham
 *          register değerlerinin fiziksel büyüklüklere çevrilmesi burada yapılır.
 *          Donanıma özgü I2C fonksiyonları bu dosyada bulunmaz; tamamı
 *          stc3100_io_t yapısı üzerinden dışarıdan alınır.
 *
 *
 * @author  Hakan Aygün
 * @date    2026
 * @version 1.0
 ******************************************************************************/

//===============================================================================
//                                  INCLUDES
//===============================================================================
#include "STC3100.h"

//===============================================================================
//                                 DEFINITIONS
//===============================================================================
#define STC3100_EXPECTED_ID  ((uint8_t)0x10U)

//===============================================================================
//                              TYPE DEFINITION
//===============================================================================
typedef enum {
	STC3100_MODE_STANDBY     = 0x00U,
	STC3100_MODE_MIXED_14BIT = 0x10U
} stc3100_mode_config_e;

typedef enum {
	STC3100_CONTROL_NORMAL          = 0x02U,
	STC3100_CONTROL_RESET_GAS_GAUGE = 0x04U
} stc3100_control_config_e;

//===============================================================================
//                              GLOBAL FUNCTIONS
//===============================================================================
/*
 * STC3100 sürücüsünü başlatır.
 *
 * İşlem sırası:
 * 1. Kullanıcıdan gelen IO fonksiyonlarını doğrular.
 * 2. STC3100 kimlik register'ını okur.
 * 3. Entegreyi normal çalışma ve mixed 14-bit ölçüm moduna alır.
 */
stc3100_error_e stc3100_init(stc3100_handle_t *ctx, const stc3100_io_t *io) {

	if (!ctx || !io) {
		return STC3100_ERROR_INVALID_PARAM;
	}

	if (!io->write_register || !io->read_register || !io->delay) {
		return STC3100_ERROR_INVALID_PARAM;
	}

	if (ctx->is_initialized) {
		return STC3100_OK;
	}

	ctx->state = STC3100_STATE_UNINITIALIZED;
	ctx->io = *io;
	ctx->is_initialized = false;

	ctx->data.voltage = 0.0f;
	ctx->data.current = 0.0f;
	ctx->data.temperature = 0.0f;
	ctx->data.charge = 0.0f;

	uint8_t chip_id = 0U;
	if (!ctx->io.read_register(STC3100_REG_ID0, &chip_id, 1U)) {
		ctx->state = STC3100_STATE_ERROR;
		return STC3100_ERROR_FAIL;
	}

	if (chip_id != STC3100_EXPECTED_ID) {
		ctx->state = STC3100_STATE_ERROR;
		return STC3100_ERROR_INVALID_PARAM;
	}

	if (!ctx->io.write_register(STC3100_REG_CTRL, STC3100_CONTROL_NORMAL)) {
		ctx->state = STC3100_STATE_ERROR;
		return STC3100_ERROR_FAIL;
	}

	if (!ctx->io.write_register(STC3100_REG_MODE, STC3100_MODE_MIXED_14BIT)) {
		ctx->state = STC3100_STATE_ERROR;
		return STC3100_ERROR_FAIL;
	}

	ctx->is_initialized = true;
	ctx->state = STC3100_STATE_IDLE;

	return STC3100_OK;
}

/*
 * STC3100 üzerindeki tüm ölçüm verilerini tek ardışık okuma ile günceller.
 *
 * STC3100 veri sayfası, tutarlı ölçüm almak için şarj register'ından başlayarak
 * 10 byte ardışık okuma yapılmasını önerir. Bu fonksiyon şarj, akım, gerilim ve
 * sıcaklık değerlerini tek seferde okur ve ctx->data içine yazar.
 */
stc3100_error_e stc3100_update_all_data(stc3100_handle_t *ctx) {

	if (!ctx) {
		return STC3100_ERROR_INVALID_PARAM;
	}

	if (!ctx->is_initialized) {
		return STC3100_ERROR_NOT_INITIALIZED;
	}

	if (ctx->state != STC3100_STATE_IDLE) {
		return STC3100_ERROR_BUSY;
	}

	ctx->state = STC3100_STATE_BUSY;

	uint8_t rx_buffer[10] = { 0U };

	if (!ctx->io.read_register(STC3100_REG_CHARGE_LOW, rx_buffer, (uint16_t)sizeof(rx_buffer))) {
		ctx->state = STC3100_STATE_IDLE;
		return STC3100_ERROR_TIMEOUT;
	}

	int16_t raw_charge = (int16_t)(((uint16_t)rx_buffer[1] << 8) | rx_buffer[0]);

	int16_t raw_current = (int16_t)(((uint16_t)rx_buffer[5] << 8) | rx_buffer[4]);
	raw_current &= 0x3FFF;
	if ((raw_current & 0x2000) != 0) {
		raw_current |= (int16_t)0xC000;
	}

	uint16_t raw_voltage = (uint16_t)(((uint16_t)rx_buffer[7] << 8) | rx_buffer[6]);
	raw_voltage &= 0x0FFFU;

	int16_t raw_temp = (int16_t)(((uint16_t)rx_buffer[9] << 8) | rx_buffer[8]);
	raw_temp &= 0x0FFF;
	if ((raw_temp & 0x0800) != 0) {
		raw_temp |= (int16_t)0xF000;
	}

	ctx->data.charge = (float)raw_charge * 6.70f;
	ctx->data.current = (float)raw_current * 11.77f / 1000.0f;
	ctx->data.voltage = (float)raw_voltage * 2.44f / 1000.0f;
	ctx->data.temperature = (float)raw_temp * 0.125f;

	ctx->state = STC3100_STATE_IDLE;

	return STC3100_OK;
}
