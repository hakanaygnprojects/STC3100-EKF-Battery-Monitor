# STC3100 EKF Batarya Sürücüsü

![STC3100 EKF batarya ölçüm devresi](./schematic.png)

Bu kütüphane, STC3100 batarya izleme entegresinden okunan gerilim, akım, sıcaklık ve coulomb counter verileriyle batarya doluluk oranı (SoC) hesaplamak için hazırlanmıştır. SoC hesabında OCV tablosu, iç direnç modeli ve basit EKF düzeltmesi birlikte kullanılır.

@Author: Hakan Aygün

## Özellikler

- STC3100 için donanımdan bağımsız düşük seviye sürücü.
- EKF tabanlı SoC kestirimi.
- OCV -> SoC ve SoC -> OCV doğrusal interpolasyon tabloları.
- SoC'ye bağlı iç direnç tablosu.
- Platform bağımsız I2C ve delay bağlantısı.
- Opsiyonel şarj bağlı algılama callback'i.
- Opsiyonel hata bildirimi callback'i.
- Varsayılan olarak kapalı STM32F4 flash SoC saklama desteği.
- `app_log` üzerinden taşınabilir log altyapısı.

## Dosya Yapısı

| Dosya                 | Açıklama                                                                              |
| --------------------- | ------------------------------------------------------------------------------------- |
| `STC3100.h`           | STC3100 register tanımları, sürücü handle yapısı ve düşük seviye IO struct'ı.         |
| `STC3100.c`           | STC3100 başlatma, ardışık ölçüm okuma ve ham veriyi fiziksel değerlere çevirme.       |
| `app_layer_battery.h` | Kullanıcı ayarları, platform struct'ı ve uygulama API fonksiyonları.                  |
| `app_layer_battery.c` | EKF, OCV tablosu, iç direnç modeli, platform bağlantısı ve opsiyonel flash işlemleri. |
| `app_log.h`           | Log makroları ve log açma/kapatma API'si.                                             |
| `app_log.c`           | Runtime log kontrolü ve isteğe bağlı STM32 USB CDC printf yönlendirmesi.              |

## Hızlı Kullanım

Uygulama başlangıcında önce platform fonksiyonları hazırlanır, ardından batarya katmanı başlatılır. Ana döngüde veya periyodik task içinde `App_Battery_Process()` çağrılır. Okuma değerleri `Get` fonksiyonlarıyla alınır.

```c
#include "app_layer_battery.h"
#include "app_log.h"

static bool my_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t data);
static bool my_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
static void my_delay_ms(uint32_t ms);
static bool my_charger_connected(void);
static void my_battery_error(app_battery_error_e error);

int main(void) {
	App_Log_Init();
	App_Log_Set_Enabled(true);

	app_battery_platform_t battery_platform = {
		.i2c_write_register = my_i2c_write,
		.i2c_read_register = my_i2c_read,
		.delay_ms = my_delay_ms,
		.is_charger_connected = my_charger_connected,
		.error_handler = my_battery_error,
	};

	App_Battery_Init_With_Platform(&battery_platform);

	while (1) {
		if (App_Battery_Process()) {
			float soc = App_Battery_Get_SoC();
			float voltage = App_Battery_Get_Voltage();
			float current = App_Battery_Get_Current();
			float temperature = App_Battery_Get_Temperature();

			(void)soc;
			(void)voltage;
			(void)current;
			(void)temperature;
		}

		my_delay_ms(250);
	}
}
```

## Temel Akış

1. `App_Log_Init()` çağrılır.
2. İstenirse `App_Log_Set_Enabled(true)` ile log açılır.
3. Platforma ait I2C, delay, şarj algılama ve hata fonksiyonları `app_battery_platform_t` içine bağlanır.
4. `App_Battery_Init_With_Platform(&battery_platform)` çağrılır.
5. Periyodik olarak `App_Battery_Process()` çağrılır.
6. `App_Battery_Get_SoC()`, `App_Battery_Get_Voltage()`, `App_Battery_Get_Current()` ve `App_Battery_Get_Temperature()` ile son ölçüm değerleri okunur.

Kullanım isteğe bağlı olarak iki adımda da yapılabilir:

```c
App_Battery_Set_Platform(&battery_platform);
App_Battery_Init();
```

## Önemli Fonksiyonlar

### `App_Battery_Init_With_Platform`

Platform fonksiyonlarını kaydeder ve batarya katmanını başlatır. STC3100 kimlik register'ı kontrol edilir, entegre ölçüm moduna alınır, ilk geçerli gerilim okunur ve başlangıç SoC değeri belirlenir.

Flash kapalıysa başlangıç SoC değeri OCV tablosundan hesaplanır. Flash açıksa geçerli flash kaydı ile OCV hesabı karşılaştırılır. Aradaki fark `APP_BATTERY_BOOT_SOC_TRUST_THRESHOLD` değerinden küçükse flash değeri, büyükse OCV değeri kullanılır.

### `App_Battery_Process`

Periyodik çağrılması gereken ana işlem fonksiyonudur. STC3100 verilerini okur, coulomb counter farkından SoC tahmini yapar, terminal gerilimiyle EKF düzeltmesi uygular ve tam doluluk algılanırsa SoC değerini yüzde 100'e eşitler.

Önerilen çağrı aralığı yaklaşık 250 ms'dir.

### `App_Battery_Get_SoC`

Son hesaplanan SoC değerini yüzde olarak döndürür. Örnek: `87.5f` değeri yüzde 87.5 anlamına gelir.

### `App_Battery_Save_SoC_To_Flash`

Flash saklama açıksa güncel SoC değerini STM32F4 flash alanına yazar. Flash saklama kapalıysa hata üretmeden çıkar ve yalnızca log basar.

Bu fonksiyon çok sık çağrılmamalıdır. Flash ömrünü korumak için cihaz kapanmadan önce, belirli uzun aralıklarla veya anlamlı SoC değişimlerinde çağrılması önerilir.

## Platform Struct Mantığı

Bu kütüphanenin başka platformlara taşınmasını sağlayan ana yapı `app_battery_platform_t` yapısıdır.

```c
typedef struct {
	bool (*i2c_write_register)(uint8_t device_addr, uint8_t reg_addr, uint8_t data);
	bool (*i2c_read_register)(uint8_t device_addr, uint8_t reg_addr, uint8_t *data, uint16_t len);
	void (*delay_ms)(uint32_t ms);
	bool (*is_charger_connected)(void);
	void (*error_handler)(app_battery_error_e error);
} app_battery_platform_t;
```

Zorunlu fonksiyonlar:

- `i2c_write_register`
- `i2c_read_register`
- `delay_ms`

İsteğe bağlı fonksiyonlar:

- `is_charger_connected`
- `error_handler`

`is_charger_connected` verilmezse sürücü yine çalışır. Sadece tam doluluk kilitleme algısı devre dışı kalır.

`error_handler` verilmezse sürücü yine çalışır. Hatalar sadece `App_Battery_Process()` gibi fonksiyonların dönüş değerinden ve loglardan takip edilir.

## STM32 HAL I2C Kullanımı

Sadece STM32 HAL I2C adaptörünü otomatik kullanmak isterseniz derleme ayarınıza veya proje başındaki config dosyanıza şu makroyu ekleyebilirsiniz:

```c
#define APP_BATTERY_ENABLE_STM32_HAL_I2C  1
```

Varsayılan I2C handle adı `hi2c1` olarak kabul edilir. Farklı bir handle kullanılıyorsa:

```c
#define APP_BATTERY_STM32_I2C_HANDLE  hi2c2
```

Bu kullanımda projede `stm32f4xx_hal.h`, I2C HAL modülü ve ilgili `I2C_HandleTypeDef` tanımı bulunmalıdır.

Makro kapalıyken STM32 HAL başlıklarına ihtiyaç yoktur. Bu sürümde varsayılan değer STM32 HAL I2C kullanımına uygun olacak şekilde açıktır; başka platforma taşırken bu makroyu `0` yapın veya derleme ayarından override edin.

## STM32F411 / STM32F4 Flash Saklama

Flash kayıtları varsayılan olarak kapalıdır:

```c
#define APP_BATTERY_ENABLE_STM32F4_FLASH  0
```

Flash ile SoC saklamak için bu makroyu 1 yapın:

```c
#define APP_BATTERY_ENABLE_STM32F4_FLASH  1
```

Gerekenler:

- STM32F4 HAL flash sürücüsü projede açık olmalı.
- `stm32f4xx_hal.h` erişilebilir olmalı.
- Kullanılan flash sektörünün uygulama kodu, bootloader, ayar alanı veya başka veriyle çakışmadığı kontrol edilmeli.
- Varsayılan sektör `FLASH_SECTOR_7`, varsayılan adres `0x08060000U`, varsayılan boyut `128 KB` olarak ayarlanmıştır.
- STM32F411 üzerinde flash haritanızı mutlaka kontrol edin. Kartın gerçek flash boyutu ve linker script yerleşimi farklı olabilir.

Flash alanını değiştirmek için:

```c
#define APP_BATTERY_ENABLE_STM32F4_FLASH          1
#define APP_BATTERY_STM32F4_FLASH_SECTOR          FLASH_SECTOR_7
#define APP_BATTERY_STM32F4_FLASH_ADDR            0x08060000U
#define APP_BATTERY_STM32F4_FLASH_SIZE_BYTES      (128U * 1024U)
```

Flash açık değilken `App_Battery_Save_SoC_To_Flash()` güvenle çağrılabilir; kayıt yazılmaz ve HAL flash fonksiyonları derlemeye girmez.

## Arduino, Raspberry Pi, Nuvoton ve FPGA Kullanımı

Bu sürücü doğrudan STM32'ye bağlı değildir. Platforma özel fonksiyonlar struct içine bağlandığı sürece farklı kartlarda kullanılabilir.

Arduino tarafında `i2c_write_register` ve `i2c_read_register` fonksiyonları `Wire` kütüphanesiyle yazılır. `delay_ms` için `delay` fonksiyonu bağlanabilir.

Raspberry Pi veya Linux tabanlı sistemlerde `i2c-dev` üzerinden register yazma/okuma fonksiyonları hazırlanır. `delay_ms` için `usleep` veya benzeri bir fonksiyon kullanılabilir.

Nuvoton tarafında Nuvoton I2C sürücü fonksiyonları aynı imzaya uyarlanır.

FPGA veya soft-core sistemlerde özel I2C master register arayüzü varsa, bu arayüz yine `i2c_write_register` ve `i2c_read_register` imzalarına sarılır.

Önemli olan tek şart, STC3100'ün register adresine yazma ve ardışık register okuma işlemlerinin doğru yapılmasıdır.

## Kullanıcı Ayarları

| Makro                                  | Varsayılan | Açıklama                                             |
| -------------------------------------- | ---------- | ---------------------------------------------------- |
| `APP_BATTERY_STC3100_I2C_ADDR`         | `0xE0`     | STC3100 8-bit I2C adresi.                            |
| `APP_BATTERY_CAPACITY_MAH`             | `900.0f`   | Batarya nominal kapasitesi.                          |
| `APP_BATTERY_RSENSE_MOHM`              | `10.0f`    | Akım ölçüm direnç değeri, miliohm.                   |
| `APP_BATTERY_FULL_VOLTAGE_THRESHOLD`   | `4.15f`    | Tam dolu algısı için gerilim eşiği.                  |
| `APP_BATTERY_FULL_CURRENT_ABS_A`       | `0.05f`    | Tam dolu algısı için akım mutlak eşik değeri.        |
| `APP_BATTERY_FULL_DEBOUNCE_COUNT`      | `8U`       | Tam dolu algısının kaç döngü üst üste doğrulanacağı. |
| `APP_BATTERY_BOOT_SOC_TRUST_THRESHOLD` | `0.05f`    | Flash SoC ile OCV SoC farkı için güven eşiği.        |
| `APP_BATTERY_ENABLE_STM32_HAL_I2C`     | `1`        | STM32 HAL I2C adaptörünü açar.                       |
| `APP_BATTERY_ENABLE_STM32F4_FLASH`     | `0`        | STM32F4 flash SoC saklamayı açar.                    |

## Log Kullanımı

Log varsayılan olarak kapalı başlar.

```c
App_Log_Init();
App_Log_Set_Enabled(true);
```

Varsayılan log çıktısı `printf` ile verilir. STM32 USB CDC üzerinden `printf` yönlendirmek isterseniz:

```c
#define APP_LOG_USE_STM32_USB_CDC  1
```

Bu makro kapalıyken `usbd_cdc_if.h` ve USB CDC fonksiyonları derlemeye girmez.

## Entegrasyon Notları

- `App_Battery_Process()` düzenli çağrılmazsa SoC kestirimi sağlıklı olmaz.
- STC3100 I2C okuma fonksiyonu ardışık okuma desteklemelidir.
- Batarya kimyası farklıysa OCV ve iç direnç tabloları uygulamanıza göre güncellenmelidir.
- `APP_BATTERY_CAPACITY_MAH` ve `APP_BATTERY_RSENSE_MOHM` gerçek donanımınıza göre ayarlanmalıdır.
- Flash saklama açıkken flash sektörü seçimi linker script ve uygulama yerleşimiyle birlikte kontrol edilmelidir.

## Lisans ve Sahiplik

Yazar: Hakan Aygün

Bu sürücü Hakan Aygün'e aittir. Projede veya türevlerinde kullanılırken yazar bilgisinin korunması önerilir.
