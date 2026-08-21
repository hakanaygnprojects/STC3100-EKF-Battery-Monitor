/******************************************************************************
 * @file    app_layer_battery.c
 * @brief   STC3100 tabanlı EKF batarya uygulama katmanı.
 * @details Bu dosya STC3100 ölçümlerinden SoC kestirimi üretir. Başka proje veya
 *          platformlardan kalmış doğrudan sistem çağrıları bu katmandan
 *          çıkarılmıştır. I2C, gecikme, şarj algılama ve hata bildirme işleri
 *          app_battery_platform_t yapısı üzerinden kullanıcıya bırakılmıştır.
 *
 *          FLASH KAYITLARI VARSAYILAN OLARAK KAPALIDIR.
 *          STM32F411 / STM32F4 flash saklama özelliğini kullanmak için
 *          APP_BATTERY_ENABLE_STM32F4_FLASH makrosunu 1 yapın.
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
#include "app_layer_battery.h"
#include "app_log.h"

#include <stddef.h>
#include <string.h>

#if (APP_BATTERY_ENABLE_STM32_HAL_I2C || APP_BATTERY_ENABLE_STM32F4_FLASH)
#include "stm32f4xx_hal.h"
#endif

//===============================================================================
//                                 DEFINITIONS
//===============================================================================
#define EKF_Q                                  5e-5f
#define EKF_R                                  5e-3f
#define APP_BATTERY_STARTUP_MIN_VOLTAGE        2.5f
#define APP_BATTERY_STARTUP_READ_RETRY         50U
#define APP_BATTERY_INIT_RETRY                 3U
#define APP_BATTERY_FLASH_MAGIC                0x4841474EU
#define APP_BATTERY_FLASH_EMPTY_WORD           0xFFFFFFFFU

#if APP_BATTERY_ENABLE_STM32F4_FLASH
#define APP_BATTERY_FLASH_END_ADDR \
	(APP_BATTERY_STM32F4_FLASH_ADDR + APP_BATTERY_STM32F4_FLASH_SIZE_BYTES)
#endif

//===============================================================================
//                              TYPE DEFINITION
//===============================================================================
typedef struct {
	float voltage;
	float soc;
} ocv_point_t;

typedef struct {
	float soc;
	float r_int;
} r_int_point_t;

typedef struct {
	float soc_estimate;
	float error_covariance;
} ekf_state_t;

#if APP_BATTERY_ENABLE_STM32F4_FLASH
typedef struct {
	bool found_valid;
	uint32_t latest_addr;
	uint32_t latest_seq;
	float latest_soc;

	bool found_blank;
	uint32_t first_blank_addr;
} flash_scan_result_t;
#endif

//===============================================================================
//                          STATIC FUNCTION PROTOTYPES
//===============================================================================
static bool battery_init_internal(void);
static bool platform_is_valid(const app_battery_platform_t *platform);
static void report_error(app_battery_error_e error);
static float normalize_current(float stc_current);

static bool platform_i2c_write(uint8_t reg_addr, uint8_t data);
static bool platform_i2c_read(uint8_t reg_addr, uint8_t *data, uint16_t len);
static void platform_delay(uint32_t ms);

static float lookup_ocv_to_soc_linear_interpolation(float voltage);
static float lookup_soc_to_ocv_linear_interpolation(float soc);
static float lookup_rint_linear_interpolation(float soc);

static void ekf_predict(float delta_soc);
static void ekf_update(float voltage_meas, float current_meas);

static float flash_read_soc(void);
static bool flash_write_soc(float soc);

#if APP_BATTERY_ENABLE_STM32F4_FLASH
static uint32_t float_to_u32(float value);
static float u32_to_float(uint32_t raw);
static bool seq_is_newer(uint32_t a, uint32_t b);
static uint32_t flash_record_calc_checksum(uint32_t magic, uint32_t soc_raw, uint32_t seq_num);
static bool flash_record_is_blank(const battery_flash_record_t *rec);
static bool flash_record_is_valid(const battery_flash_record_t *rec, float *soc_out);
static void flash_scan_sector(flash_scan_result_t *result);
static bool flash_erase_battery_sector(void);
static bool flash_program_word_checked(uint32_t addr, uint32_t data);
#endif

#if APP_BATTERY_ENABLE_STM32_HAL_I2C
static bool stm32_hal_i2c_write(uint8_t device_addr, uint8_t reg_addr, uint8_t data);
static bool stm32_hal_i2c_read(uint8_t device_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
static void stm32_hal_delay(uint32_t ms);
extern I2C_HandleTypeDef APP_BATTERY_STM32_I2C_HANDLE;
#endif

//==============================================================================
//                               LOOKUP TABLE
//===============================================================================
static const ocv_point_t OCV_LOOKUP_TABLE[] = {
	{ 3.000f, 0.00f },
	{ 3.200f, 0.03f },
	{ 3.400f, 0.08f },
	{ 3.500f, 0.13f },
	{ 3.580f, 0.20f },
	{ 3.630f, 0.30f },
	{ 3.680f, 0.40f },
	{ 3.720f, 0.50f },
	{ 3.770f, 0.60f },
	{ 3.840f, 0.70f },
	{ 3.930f, 0.80f },
	{ 4.050f, 0.90f },
	{ 4.150f, 0.97f },
	{ 4.200f, 1.00f },
};

static const r_int_point_t RINT_LOOKUP_TABLE[] = {
	{ 0.00f, 0.068f },
	{ 0.05f, 0.062f },
	{ 0.10f, 0.057f },
	{ 0.20f, 0.052f },
	{ 0.30f, 0.050f },
	{ 0.50f, 0.049f },
	{ 0.70f, 0.050f },
	{ 0.80f, 0.052f },
	{ 0.90f, 0.056f },
	{ 0.95f, 0.061f },
	{ 1.00f, 0.067f },
};

#define OCV_LOOKUP_TABLE_LEN   (sizeof(OCV_LOOKUP_TABLE) / sizeof(OCV_LOOKUP_TABLE[0]))
#define RINT_LOOKUP_TABLE_LEN  (sizeof(RINT_LOOKUP_TABLE) / sizeof(RINT_LOOKUP_TABLE[0]))

//===============================================================================
//                               GLOBAL VARIABLES
//===============================================================================
static stc3100_handle_t stc3100_handle_struct;
static ekf_state_t ekf;
static app_battery_platform_t battery_platform;
static bool battery_platform_ready = false;
static bool battery_initialized = false;
static int16_t son_donanim_sarj_mah = 0;

//===============================================================================
//                              GLOBAL FUNCTIONS
//===============================================================================
bool App_Battery_Set_Platform(const app_battery_platform_t *platform) {

	if (!platform_is_valid(platform)) {
		LOG_ERROR("[BATARYA] Platform yapısı geçersiz. I2C ve delay fonksiyonları zorunludur.");
		return false;
	}

	battery_platform = *platform;
	battery_platform_ready = true;
	return true;
}

bool App_Battery_Init_With_Platform(const app_battery_platform_t *platform) {

	if ((platform != NULL) && !App_Battery_Set_Platform(platform)) {
		report_error(APP_BATTERY_ERROR_PLATFORM_NOT_READY);
		return false;
	}

	return battery_init_internal();
}

void App_Battery_Init(void) {
	(void)battery_init_internal();
}

/*
 * EKF SoC güncellemesi.
 *
 * Bu fonksiyon periyodik çağrılmalıdır. STC3100 için 250 ms civarı çağrı aralığı
 * uygundur. Önce donanımsal coulomb counter ile tahmin yapılır, sonra terminal
 * gerilimi batarya modeliyle karşılaştırılarak EKF düzeltmesi uygulanır.
 */
bool App_Battery_Process(void) {

	static uint8_t full_charge_debounce_counter = 0U;
	static bool full_charge_locked = false;

	if (!battery_initialized) {
		LOG_WARN("[BATARYA] Process çağrıldı fakat batarya katmanı başlatılmadı.");
		report_error(APP_BATTERY_ERROR_PROCESS_READ);
		return false;
	}

	if (stc3100_update_all_data(&stc3100_handle_struct) != STC3100_OK) {
		LOG_ERROR("[BATARYA] STC3100 ölçüm okuması başarısız.");
		report_error(APP_BATTERY_ERROR_PROCESS_READ);
		return false;
	}

	float voltage_meas = stc3100_handle_struct.data.voltage;
	float current_meas = normalize_current(stc3100_handle_struct.data.current);

	int16_t charge_meas = (int16_t)(stc3100_handle_struct.data.charge / 6.70f);
	int16_t delta_raw = (int16_t)(charge_meas - son_donanim_sarj_mah);
	son_donanim_sarj_mah = charge_meas;

	float delta_mah = 0.0f;
	if (APP_BATTERY_RSENSE_MOHM > 0.0f) {
		delta_mah = ((float)delta_raw * 6.70f) / APP_BATTERY_RSENSE_MOHM;
	} else {
		LOG_ERROR("[BATARYA] APP_BATTERY_RSENSE_MOHM değeri geçersiz. Coulomb tahmini bu döngüde sıfırlandı.");
	}

	float delta_soc = 0.0f;
	if (APP_BATTERY_CAPACITY_MAH > 0.0f) {
		delta_soc = delta_mah / APP_BATTERY_CAPACITY_MAH;
	} else {
		LOG_ERROR("[BATARYA] APP_BATTERY_CAPACITY_MAH değeri geçersiz. SoC tahmini bu döngüde sabit tutuldu.");
	}

	LOG_WARN("[BATARYA] Ölçüm | V: %.3f V | I: %.3f A | Ham şarj: %d | dHam: %d | dSoC: %.5f",
			 voltage_meas, current_meas, charge_meas, delta_raw, delta_soc);

	ekf_predict(delta_soc);
	ekf_update(voltage_meas, current_meas);

	bool charger_present = false;
	if (battery_platform.is_charger_connected != NULL) {
		charger_present = battery_platform.is_charger_connected();
	}

	bool voltage_full = (voltage_meas >= APP_BATTERY_FULL_VOLTAGE_THRESHOLD);
	bool current_standby = ((current_meas > -APP_BATTERY_FULL_CURRENT_ABS_A) &&
							(current_meas < APP_BATTERY_FULL_CURRENT_ABS_A));

	if (charger_present && voltage_full && current_standby) {
		if (full_charge_debounce_counter < APP_BATTERY_FULL_DEBOUNCE_COUNT) {
			full_charge_debounce_counter++;
		}

		if (full_charge_debounce_counter >= APP_BATTERY_FULL_DEBOUNCE_COUNT) {
			ekf.soc_estimate = 1.0f;
			ekf.error_covariance = 0.0001f;

			if (!full_charge_locked) {
				full_charge_locked = true;
				LOG_INFO("[BATARYA] Tam doluluk algılandı. SoC %%100 olarak eşitlendi.");
			}
		}
	} else {
		full_charge_debounce_counter = 0U;
		full_charge_locked = false;
	}

	return true;
}

void App_Battery_Save_SoC_To_Flash(void) {

	if (!battery_initialized) {
		LOG_WARN("[BATARYA] Flash kayıt isteği yok sayıldı. Batarya katmanı henüz başlatılmadı.");
		return;
	}

	if (!flash_write_soc(ekf.soc_estimate)) {
		report_error(APP_BATTERY_ERROR_FLASH_WRITE);
	}
}

bool App_Battery_Is_Initialized(void) {
	return battery_initialized;
}

float App_Battery_Get_SoC(void) {
	return ekf.soc_estimate * 100.0f;
}

float App_Battery_Get_Voltage(void) {
	return stc3100_handle_struct.data.voltage;
}

float App_Battery_Get_Current(void) {
	return normalize_current(stc3100_handle_struct.data.current);
}

float App_Battery_Get_Temperature(void) {
	return stc3100_handle_struct.data.temperature;
}

//===============================================================================
//                              LOCAL FUNCTIONS
//===============================================================================
static bool battery_init_internal(void) {

#if APP_BATTERY_ENABLE_STM32_HAL_I2C
	if (!battery_platform_ready) {
		const app_battery_platform_t stm32_platform = {
			.i2c_write_register = stm32_hal_i2c_write,
			.i2c_read_register = stm32_hal_i2c_read,
			.delay_ms = stm32_hal_delay,
			.is_charger_connected = NULL,
			.error_handler = NULL,
		};
		(void)App_Battery_Set_Platform(&stm32_platform);
	}
#endif

	if (!battery_platform_ready) {
		LOG_ERROR("[BATARYA] Platform fonksiyonları verilmedi. App_Battery_Set_Platform çağrılmalı.");
		report_error(APP_BATTERY_ERROR_PLATFORM_NOT_READY);
		return false;
	}

	stc3100_io_t io_driver = {
		.write_register = platform_i2c_write,
		.read_register = platform_i2c_read,
		.delay = platform_delay,
	};

	bool init_success = false;
	uint8_t retry_count = APP_BATTERY_INIT_RETRY;

	while (retry_count > 0U) {
		if (stc3100_init(&stc3100_handle_struct, &io_driver) == STC3100_OK) {
			init_success = true;
			LOG_INFO("[BATARYA] STC3100 başarıyla başlatıldı.");
			break;
		}

		retry_count--;
		LOG_WARN("[BATARYA] STC3100 başlatılamadı. Kalan deneme: %u", retry_count);
		platform_delay(50U);
	}

	if (!init_success) {
		battery_initialized = false;
		report_error(APP_BATTERY_ERROR_STC3100_INIT);
		return false;
	}

	float voltage_init = 0.0f;
	float current_init = 0.0f;
	uint8_t timeout_counter = APP_BATTERY_STARTUP_READ_RETRY;

	while (timeout_counter > 0U) {
		if (stc3100_update_all_data(&stc3100_handle_struct) == STC3100_OK) {
			voltage_init = stc3100_handle_struct.data.voltage;

			if (voltage_init >= APP_BATTERY_STARTUP_MIN_VOLTAGE) {
				current_init = normalize_current(stc3100_handle_struct.data.current);
				LOG_INFO("[BATARYA] Geçerli başlangıç gerilimi okundu: %.3f V", voltage_init);
				break;
			}
		}

		timeout_counter--;
		platform_delay(50U);
	}

	if (voltage_init < APP_BATTERY_STARTUP_MIN_VOLTAGE) {
		LOG_ERROR("[BATARYA] Geçerli STC3100 başlangıç gerilimi okunamadı.");
		battery_initialized = false;
		report_error(APP_BATTERY_ERROR_INVALID_STARTUP_READ);
		return false;
	}

	float soc_flash = flash_read_soc();

	float rint_seed = 0.068f;
	float voltage_ocv = voltage_init - (current_init * rint_seed);

	if (voltage_ocv < OCV_LOOKUP_TABLE[0].voltage) {
		voltage_ocv = OCV_LOOKUP_TABLE[0].voltage;
	}

	if (voltage_ocv > OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].voltage) {
		voltage_ocv = OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].voltage;
	}

	float soc_ocv = lookup_ocv_to_soc_linear_interpolation(voltage_ocv);
	float soc_init = soc_ocv;

	if (soc_flash >= 0.0f) {
		float delta = soc_flash - soc_ocv;
		if (delta < 0.0f) {
			delta = -delta;
		}

		if (delta <= APP_BATTERY_BOOT_SOC_TRUST_THRESHOLD) {
			soc_init = soc_flash;
		}
	}

	if (soc_init < 0.0f) {
		soc_init = 0.0f;
	}

	if (soc_init > 1.0f) {
		soc_init = 1.0f;
	}

	ekf.soc_estimate = soc_init;
	ekf.error_covariance = 0.10f;
	son_donanim_sarj_mah = (int16_t)(stc3100_handle_struct.data.charge / 6.70f);
	battery_initialized = true;

	LOG_INFO("[BATARYA] Başlangıç SoC: %.2f %%", ekf.soc_estimate * 100.0f);
	return true;
}

static bool platform_is_valid(const app_battery_platform_t *platform) {
	return ((platform != NULL) &&
			(platform->i2c_write_register != NULL) &&
			(platform->i2c_read_register != NULL) &&
			(platform->delay_ms != NULL));
}

static void report_error(app_battery_error_e error) {
	if (battery_platform.error_handler != NULL) {
		battery_platform.error_handler(error);
	}
}

static float normalize_current(float stc_current) {
	if (APP_BATTERY_RSENSE_MOHM <= 0.0f) {
		return 0.0f;
	}

	return stc_current / APP_BATTERY_RSENSE_MOHM;
}

static bool platform_i2c_write(uint8_t reg_addr, uint8_t data) {
	return battery_platform.i2c_write_register(APP_BATTERY_STC3100_I2C_ADDR, reg_addr, data);
}

static bool platform_i2c_read(uint8_t reg_addr, uint8_t *data, uint16_t len) {
	return battery_platform.i2c_read_register(APP_BATTERY_STC3100_I2C_ADDR, reg_addr, data, len);
}

static void platform_delay(uint32_t ms) {
	battery_platform.delay_ms(ms);
}

static float lookup_ocv_to_soc_linear_interpolation(float voltage) {

	if (voltage <= OCV_LOOKUP_TABLE[0].voltage) {
		return OCV_LOOKUP_TABLE[0].soc;
	}

	if (voltage >= OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].voltage) {
		return OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].soc;
	}

	for (uint8_t i = 0U; i < (uint8_t)(OCV_LOOKUP_TABLE_LEN - 1U); i++) {
		if (voltage <= OCV_LOOKUP_TABLE[i + 1U].voltage) {
			float dv = OCV_LOOKUP_TABLE[i + 1U].voltage - OCV_LOOKUP_TABLE[i].voltage;
			float ds = OCV_LOOKUP_TABLE[i + 1U].soc - OCV_LOOKUP_TABLE[i].soc;
			float frac = (voltage - OCV_LOOKUP_TABLE[i].voltage) / dv;

			return OCV_LOOKUP_TABLE[i].soc + (frac * ds);
		}
	}

	return OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].soc;
}

static float lookup_soc_to_ocv_linear_interpolation(float soc) {

	if (soc <= OCV_LOOKUP_TABLE[0].soc) {
		return OCV_LOOKUP_TABLE[0].voltage;
	}

	if (soc >= OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].soc) {
		return OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].voltage;
	}

	for (uint8_t i = 0U; i < (uint8_t)(OCV_LOOKUP_TABLE_LEN - 1U); i++) {
		if (soc <= OCV_LOOKUP_TABLE[i + 1U].soc) {
			float ds = OCV_LOOKUP_TABLE[i + 1U].soc - OCV_LOOKUP_TABLE[i].soc;
			float dv = OCV_LOOKUP_TABLE[i + 1U].voltage - OCV_LOOKUP_TABLE[i].voltage;
			float frac = (soc - OCV_LOOKUP_TABLE[i].soc) / ds;

			return OCV_LOOKUP_TABLE[i].voltage + (frac * dv);
		}
	}

	return OCV_LOOKUP_TABLE[OCV_LOOKUP_TABLE_LEN - 1U].voltage;
}

static float lookup_rint_linear_interpolation(float soc) {

	if (soc <= RINT_LOOKUP_TABLE[0].soc) {
		return RINT_LOOKUP_TABLE[0].r_int;
	}

	if (soc >= RINT_LOOKUP_TABLE[RINT_LOOKUP_TABLE_LEN - 1U].soc) {
		return RINT_LOOKUP_TABLE[RINT_LOOKUP_TABLE_LEN - 1U].r_int;
	}

	for (uint8_t i = 0U; i < (uint8_t)(RINT_LOOKUP_TABLE_LEN - 1U); i++) {
		if (soc <= RINT_LOOKUP_TABLE[i + 1U].soc) {
			float ds = RINT_LOOKUP_TABLE[i + 1U].soc - RINT_LOOKUP_TABLE[i].soc;
			float dr = RINT_LOOKUP_TABLE[i + 1U].r_int - RINT_LOOKUP_TABLE[i].r_int;
			float frac = (soc - RINT_LOOKUP_TABLE[i].soc) / ds;

			return RINT_LOOKUP_TABLE[i].r_int + (frac * dr);
		}
	}

	return RINT_LOOKUP_TABLE[RINT_LOOKUP_TABLE_LEN - 1U].r_int;
}

static void ekf_predict(float delta_soc) {

	ekf.soc_estimate += delta_soc;

	if (ekf.soc_estimate < 0.0f) {
		ekf.soc_estimate = 0.0f;
	}

	if (ekf.soc_estimate > 1.0f) {
		ekf.soc_estimate = 1.0f;
	}

	ekf.error_covariance += EKF_Q;
}

static void ekf_update(float voltage_meas, float current_meas) {

	float ocv_pred = lookup_soc_to_ocv_linear_interpolation(ekf.soc_estimate);
	float rint = lookup_rint_linear_interpolation(ekf.soc_estimate);
	float voltage_pred = ocv_pred + (current_meas * rint);

	float innovation = voltage_meas - voltage_pred;
	float kalman_gain = ekf.error_covariance / (ekf.error_covariance + EKF_R);

	LOG_WARN("[BATARYA] EKF model | OCV: %.3f V | Rint: %.3f ohm | Vtahmin: %.3f V",
			 ocv_pred, rint, voltage_pred);
	LOG_WARN("[BATARYA] EKF düzeltme | Völçüm: %.3f V | Hata: %.4f V | K: %.4f",
			 voltage_meas, innovation, kalman_gain);

	ekf.soc_estimate += kalman_gain * (innovation / 1.2f);
	ekf.error_covariance = (1.0f - kalman_gain) * ekf.error_covariance;

	if (ekf.soc_estimate < 0.0f) {
		ekf.soc_estimate = 0.0f;
	}

	if (ekf.soc_estimate > 1.0f) {
		ekf.soc_estimate = 1.0f;
	}

	LOG_INFO("[BATARYA] EKF sonuç | SoC: %.2f %% | P: %.4f",
			 ekf.soc_estimate * 100.0f, ekf.error_covariance);
}

#if APP_BATTERY_ENABLE_STM32F4_FLASH
static float flash_read_soc(void) {

	flash_scan_result_t scan;
	flash_scan_sector(&scan);

	if (scan.found_valid) {
		LOG_INFO("[BATARYA] Flash okuma | Adres: 0x%08lX | Sıra: %lu | SoC: %.2f %%",
				 (unsigned long)scan.latest_addr,
				 (unsigned long)scan.latest_seq,
				 scan.latest_soc * 100.0f);

		return scan.latest_soc;
	}

	LOG_WARN("[BATARYA] Flash içinde geçerli SoC kaydı bulunamadı. OCV ile soğuk başlangıç yapılacak.");
	return -1.0f;
}

static bool flash_write_soc(float soc) {

	if (!((soc >= 0.0f) && (soc <= 1.0f))) {
		LOG_ERROR("[BATARYA] Flash yazma reddedildi. Geçersiz SoC: %.3f", soc);
		return false;
	}

	flash_scan_result_t scan;
	flash_scan_sector(&scan);

	uint32_t write_addr = 0U;
	uint32_t next_seq = scan.found_valid ? (scan.latest_seq + 1U) : 1U;

	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
						   FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

	if (scan.found_blank) {
		write_addr = scan.first_blank_addr;
	} else {
		LOG_WARN("[BATARYA] Flash sektörü dolu. Sektör silinip yeniden başlatılacak. Sıra: %lu",
				 (unsigned long)next_seq);
		if (!flash_erase_battery_sector()) {
			HAL_FLASH_Lock();
			return false;
		}
		write_addr = APP_BATTERY_STM32F4_FLASH_ADDR;
	}

	battery_flash_record_t rec;
	rec.magic = APP_BATTERY_FLASH_MAGIC;
	rec.soc_raw = float_to_u32(soc);
	rec.seq_num = next_seq;
	rec.checksum = flash_record_calc_checksum(rec.magic, rec.soc_raw, rec.seq_num);

	bool ok = true;
	ok = ok && flash_program_word_checked(write_addr + 4U, rec.soc_raw);
	ok = ok && flash_program_word_checked(write_addr + 8U, rec.seq_num);
	ok = ok && flash_program_word_checked(write_addr + 12U, rec.checksum);
	ok = ok && flash_program_word_checked(write_addr + 0U, rec.magic);

	HAL_FLASH_Lock();

	if (!ok) {
		LOG_ERROR("[BATARYA] Flash yazma sırası başarısız. Adres: 0x%08lX", (unsigned long)write_addr);
		return false;
	}

	LOG_INFO("[BATARYA] Flash yazma başarılı | Adres: 0x%08lX | Sıra: %lu | SoC: %.2f %%",
			 (unsigned long)write_addr, (unsigned long)rec.seq_num, soc * 100.0f);

	return true;
}

static bool flash_erase_battery_sector(void) {

	FLASH_EraseInitTypeDef erase = { 0 };
	uint32_t sector_error = 0U;

	erase.TypeErase = FLASH_TYPEERASE_SECTORS;
	erase.Sector = APP_BATTERY_STM32F4_FLASH_SECTOR;
	erase.NbSectors = 1U;
	erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

	if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK) {
		LOG_ERROR("[BATARYA] Flash silme başarısız. HAL hata: 0x%08lX", (unsigned long)HAL_FLASH_GetError());
		return false;
	}

	if (sector_error != 0xFFFFFFFFU) {
		LOG_ERROR("[BATARYA] Flash sektör hata durumu: 0x%08lX", (unsigned long)sector_error);
		return false;
	}

	return true;
}

static bool flash_program_word_checked(uint32_t addr, uint32_t data) {

	if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, data) != HAL_OK) {
		LOG_ERROR("[BATARYA] Flash programlama başarısız. Adres: 0x%08lX | HAL hata: 0x%08lX",
				  (unsigned long)addr, (unsigned long)HAL_FLASH_GetError());
		return false;
	}

	return true;
}

static uint32_t float_to_u32(float value) {
	uint32_t raw;
	memcpy(&raw, &value, sizeof(raw));
	return raw;
}

static float u32_to_float(uint32_t raw) {
	float value;
	memcpy(&value, &raw, sizeof(value));
	return value;
}

static bool seq_is_newer(uint32_t a, uint32_t b) {
	return ((int32_t)(a - b) > 0);
}

static uint32_t flash_record_calc_checksum(uint32_t magic, uint32_t soc_raw, uint32_t seq_num) {
	return (magic ^ soc_raw ^ seq_num);
}

static bool flash_record_is_blank(const battery_flash_record_t *rec) {
	return ((rec->magic == APP_BATTERY_FLASH_EMPTY_WORD) &&
			(rec->soc_raw == APP_BATTERY_FLASH_EMPTY_WORD) &&
			(rec->seq_num == APP_BATTERY_FLASH_EMPTY_WORD) &&
			(rec->checksum == APP_BATTERY_FLASH_EMPTY_WORD));
}

static bool flash_record_is_valid(const battery_flash_record_t *rec, float *soc_out) {

	if (rec->magic != APP_BATTERY_FLASH_MAGIC) {
		return false;
	}

	uint32_t expected_checksum = flash_record_calc_checksum(rec->magic, rec->soc_raw, rec->seq_num);
	if (rec->checksum != expected_checksum) {
		return false;
	}

	float soc = u32_to_float(rec->soc_raw);
	if (!((soc >= 0.0f) && (soc <= 1.0f))) {
		return false;
	}

	if (soc_out != NULL) {
		*soc_out = soc;
	}

	return true;
}

static void flash_scan_sector(flash_scan_result_t *result) {

	memset(result, 0, sizeof(*result));

	for (uint32_t addr = APP_BATTERY_STM32F4_FLASH_ADDR;
		 (addr + sizeof(battery_flash_record_t)) <= APP_BATTERY_FLASH_END_ADDR;
		 addr += sizeof(battery_flash_record_t)) {

		const battery_flash_record_t *rec = (const battery_flash_record_t *)addr;
		float soc = -1.0f;

		if (flash_record_is_valid(rec, &soc)) {
			if (!result->found_valid || seq_is_newer(rec->seq_num, result->latest_seq)) {
				result->found_valid = true;
				result->latest_addr = addr;
				result->latest_seq = rec->seq_num;
				result->latest_soc = soc;
			}
		} else if (!result->found_blank && flash_record_is_blank(rec)) {
			result->found_blank = true;
			result->first_blank_addr = addr;
		}
	}
}
#else
static float flash_read_soc(void) {
	LOG_DEBUG("[BATARYA] Flash saklama kapalı. Başlangıç SoC değeri OCV tablosundan alınacak.");
	return -1.0f;
}

static bool flash_write_soc(float soc) {
	(void)soc;
	LOG_WARN("[BATARYA] Flash saklama kapalı. APP_BATTERY_ENABLE_STM32F4_FLASH 1 yapılmadan kayıt yazılmaz.");
	return true;
}
#endif

#if APP_BATTERY_ENABLE_STM32_HAL_I2C
static bool stm32_hal_i2c_write(uint8_t device_addr, uint8_t reg_addr, uint8_t data) {
	return (HAL_I2C_Mem_Write(&APP_BATTERY_STM32_I2C_HANDLE,
							  device_addr,
							  reg_addr,
							  I2C_MEMADD_SIZE_8BIT,
							  &data,
							  1U,
							  APP_BATTERY_I2C_TIMEOUT_MS) == HAL_OK);
}

static bool stm32_hal_i2c_read(uint8_t device_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
	return (HAL_I2C_Mem_Read(&APP_BATTERY_STM32_I2C_HANDLE,
							 device_addr,
							 reg_addr,
							 I2C_MEMADD_SIZE_8BIT,
							 data,
							 len,
							 APP_BATTERY_I2C_TIMEOUT_MS) == HAL_OK);
}

static void stm32_hal_delay(uint32_t ms) {
	HAL_Delay(ms);
}
#endif
