# JK-BMS OLED монитор (ESP32-C3 SuperMini + OLED 72x40)

Прошивка для ESP32-C3 (плата на COM41) с OLED-дисплеем: подключается по Bluetooth LE
к JK-BMS **JK-B1A8S20P** и показывает заряд батареи (SOC, остаток/ёмкость в Ач).

**Только чтение**: отправляются исключительно запросы `0x97` (информация об устройстве)
и `0x96` (поток телеметрии ячеек). Настройки, MOSFET, балансир и прочие управляющие
команды не отправляются.

## Проверено на железе

- ESP32-C3 (QFN32 rev v0.4), 4 МБ flash, USB-Serial/JTAG, COM41
- OLED SSD1306 72x40 I2C: SDA = GPIO5, SCL = GPIO6, адрес 0x3C
- JK-B1A8S20P, HW 19H, SW 19.33, протокол `JK02_32S`
- Результат: SOC 27%, 54.48/200 Ah, 24.22 V, SOH 100%, CRC-ошибок 0

## Экран

- `SCAN JK-BMS` — поиск BMS по BLE (имя с `JK` или сервис `FFE0`)
- `CONNECT...` — подключение
- `WAIT DATA` — подключено, ожидание кадров
- Основной экран: крупно `SOC %`, снизу `остаток/ёмкость Ah`

## Сборка и прошивка

```powershell
cd C:\Users\user\Documents\PlatformIO\Projects\jk-bms-oled
C:\Users\user\.platformio\penv\Scripts\pio.exe run -t upload
```

Монитор последовательного порта (отладочный лог):

```powershell
C:\Users\user\.platformio\penv\Scripts\pio.exe device monitor
```

## Если другой дисплей

Для OLED 128x64 в `platformio.ini` добавьте в `build_flags` флаг `-D OLED_128X64=1`
(пример закомментирован в файле). Пины I2C меняются флагами `OLED_SDA` / `OLED_SCL`.

## Протокол (кратко)

- Сервис BLE `0000FFE0-0000-1000-8000-00805F9B34FB`, характеристика `0000FFE1-...`
- Запрос: 20 байт `AA 55 90 EB <cmd> 00 ... <sum8>`
- Ответ: 300 байт `55 AA EB 90 <type> <counter> ... <sum8>`
- `0x02` — телеметрия: SOC = байт `141 + off` (для JK02_32S `off = 32`),
  остаток = u32 `142 + off` (мАч), ёмкость = u32 `146 + off` (мАч),
  напряжение = u32 `118 + off` (мВ), ток = s32 `126 + off` (мА)
- `0x03` — инфо об устройстве: модель (6..21), HW (22..29), SW (30..37);
  SW >= 11 → `JK02_32S`, иначе `JK02_24S`

## Файлы

- `src/main.cpp` — прошивка
- `platformio.ini` — конфигурация PlatformIO
- `README.md` — описание

Локальный бэкап исходной flash платы в репозиторий не входит (игнорируется `.gitignore`).
