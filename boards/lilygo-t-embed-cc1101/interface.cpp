#include "idf/launcher_platform.h"
#include "powerSave.h"
#include <globals.h>
#include <interface.h>

#include <SPI.h>
#include <Wire.h>
// Charger chip + fuel gauge, CC1101 board only; encoder on both variants
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/encoder.h"
#include "hal/power/gauge.h"
#include "hal/power/pmic.h"
#include "idf/launcher_platform.h"

#define BATTERY_DESIGN_CAPACITY 1300
// LilyGO caps this board's programmed charge current at 600 mA (manufacturer
// README, 1300 mAh pack). The BQ25896 steps in 64 mA and XPowersLib rejects
// non-multiples, so the largest step <= 600 mA is 576 mA.
#define TE_CHARGE_CURRENT_MA 576

#if defined(ORBIT_UI)
// orbit_bridge.cpp polls this to synthesize Fn+` (cancel text entry). This
// board has no keyboard, so it simply never goes true; the encoder path in
// plat::poll() handles text entry instead.
bool fn_key_pressed = false;
#endif

// ---------------------------------------------------------------------------
// Which T-Embed is this?
//
// The plain T-Embed and the CC1101 are the same ESP32-S3 with the same encoder,
// the same button and the same 170x320 ST7789 -- wired differently, and with a
// charger, a fuel gauge and three radios added on the CC1101. One binary drives
// both.
//
// The probe is the BQ25896 charger: it answers on a CC1101 board and there is
// nothing at that address on a plain one. Both boards put I2C on GPIO 8/18, so
// the bus can be brought up before knowing which board this is -- and so can
// GPIO15, which is the CC1101's power enable and the plain board's backlight.
// Everything else has to wait for the answer.
//
// The seeded configuration is the CC1101; the probe only rewrites what a plain
// T-Embed needs.
// ---------------------------------------------------------------------------
enum TEmbedVariant : uint8_t { T_EMBED_CC1101 = 0, T_EMBED_PLAIN = 1 };
static TEmbedVariant tEmbed = T_EMBED_CC1101;

// The Plus is a T-Embed CC1101 with one extra module: an nRF24L01 on the
// shared SPI bus (CS44/CE43). Everything else, PN532 included, is already
// on the plain CC1101 board, so PN532 presence cannot tell them apart -
// only the nRF24 can, probed over SPI in _setup_gpio().
static bool tEmbedPlus = false;

#define TE_I2C_SDA 8
#define TE_I2C_SCL 18
#define TE_BQ25896_ADDRESS 0x6B
#define TE_PN532_ADDRESS 0x24 // NFC reader, present on CC1101 and Plus alike
#define TE_PN532_IRQ 17
#define TE_PN532_RST 45

// Plus-only nRF24L01 (shared SPI bus: SCK11/MOSI9/MISO10, see TFT_* macros)
#define TE_NRF24_CS 44
#define TE_NRF24_CE 43
#define TE_WS2812_PIN 14 // 8x WS2812 data, CC1101/Plus boards
#define TE_IR_TX_PIN 2   // IR LED, kept off unless an installed app drives it
// Asserted before the probe: power enable on the CC1101, backlight on the plain
// board. Harmless as an output on either.
#define TE_SHARED_POWER_PIN 15

#define SEL_BTN 0
#define BTN_ACT LOW

// Pins that move between the two boards. Seeded with the CC1101's.
static int8_t pinPowerOn = TE_SHARED_POWER_PIN;
static int8_t pinBack = 6; // no back button on the plain board
static int8_t pinEncA = 4;
static int8_t pinEncB = 5;
static int8_t pinBacklight = TFT_BL;
static gpio_num_t pinWakeup = GPIO_NUM_6;

// Plain T-Embed
#define TE_PLAIN_POWER_ON 46
#define TE_PLAIN_ENC_A 2
#define TE_PLAIN_ENC_B 1
#define TE_PLAIN_BACKLIGHT 15
#define TE_PLAIN_BAT_PIN 4 // battery divider, 1:2
#define TE_PLAIN_TFT_CS 10
#define TE_PLAIN_TFT_DC 13
#define TE_PLAIN_TFT_RST 9
#define TE_PLAIN_TFT_SCLK 12
#define TE_PLAIN_TFT_MOSI 11
#define TE_PLAIN_SD_CS 39
#define TE_PLAIN_SD_SCK 40
#define TE_PLAIN_SD_MISO 38
#define TE_PLAIN_SD_MOSI 41

static DeviceEncoder encoderCfg() {
    DeviceEncoder cfg;
    cfg.pin_a = pinEncA;
    cfg.pin_b = pinEncB;
    cfg.pin_sel = SEL_BTN;
    cfg.pin_esc = pinBack; // -1 on the plain variant (no back button)
    return cfg;
}

/***************************************************************************************
** Function name: _detect_variant()
** Description:   ask I2C which board this is, and move everything that follows
***************************************************************************************/
static void _detect_variant() {
    launcherGpioOutput(TE_SHARED_POWER_PIN);
    launcherGpioWrite(TE_SHARED_POWER_PIN, HIGH);

    Wire.begin(TE_I2C_SDA, TE_I2C_SCL);
    Wire.beginTransmission(TE_BQ25896_ADDRESS);
    tEmbed = (Wire.endTransmission() == 0) ? T_EMBED_CC1101 : T_EMBED_PLAIN;

    if (tEmbed == T_EMBED_PLAIN) {
        pinPowerOn = TE_PLAIN_POWER_ON;
        pinBack = -1;
        pinEncA = TE_PLAIN_ENC_A;
        pinEncB = TE_PLAIN_ENC_B;
        pinBacklight = TE_PLAIN_BACKLIGHT;
        pinWakeup = GPIO_NUM_0;

        displayConfig.cs = TE_PLAIN_TFT_CS;
        displayConfig.dc = TE_PLAIN_TFT_DC;
        displayConfig.rst = TE_PLAIN_TFT_RST;
        displayConfig.sclk = TE_PLAIN_TFT_SCLK;
        displayConfig.mosi = TE_PLAIN_TFT_MOSI;
        displayConfig.miso = -1;
        displayConfig.bl = TE_PLAIN_BACKLIGHT;

        // setupSdCard() reads these globals, not the SDCARD_* macros.
        _cs = TE_PLAIN_SD_CS;
        _sck = TE_PLAIN_SD_SCK;
        _miso = TE_PLAIN_SD_MISO;
        _mosi = TE_PLAIN_SD_MOSI;

        device_name = "Lilygo T-Embed";
        ota_tag = "t-embed";
    }

    launcherConsolePrintf("Board: %s\n", tEmbed == T_EMBED_CC1101 ? "T-Embed CC1101" : "T-Embed");
}

/***************************************************************************************
** Function name: _probe_nrf24()
** Description:   is an nRF24L01 on the shared SPI bus? (i.e. is this the Plus?)
**                Runs before initDisplay() brings the bus up for the TFT, and
**                hands it back untouched: SPI.end() releases the pins, so the
**                CS/CE idle levels are re-asserted afterwards.
***************************************************************************************/
static bool _probe_nrf24() {
    launcherGpioOutput(TE_NRF24_CE);
    launcherGpioWrite(TE_NRF24_CE, LOW); // CE low: module stays in standby, cannot TX

    SPI.begin(TFT_SCLK, TFT_MISO, TFT_MOSI, TE_NRF24_CS);
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    launcherGpioWrite(TE_NRF24_CS, LOW);
    uint8_t status = SPI.transfer(0x07); // R_REGISTER | STATUS
    launcherGpioWrite(TE_NRF24_CS, HIGH);
    SPI.endTransaction();
    SPI.end();

    // SPI.end() released CS: leave the bus deselected again, CE idle low.
    launcherGpioOutput(TE_NRF24_CS);
    launcherGpioWrite(TE_NRF24_CS, HIGH);
    launcherGpioOutput(TE_NRF24_CE);
    launcherGpioWrite(TE_NRF24_CE, LOW);

    // STATUS resets to 0x0E (RX_DR/TX_DS/MAX_RT clear, RX_P_NO=111 "pipe empty").
    // No module on the bus => MISO pulls up and reads 0xFF.
    return (status & 0x7E) == 0x0E;
}

/***************************************************************************************
** Function name: _probe_pn532()
** Description:   diagnostic only (Launcher never uses the NFC reader): ask the
**                PN532 for its firmware version the way LilyGO's own example
**                does - RST high, 100 kHz I2C, GetFirmwareVersion command, wait
**                for the IRQ line, read the response frame. A bare address ACK
**                probe NACKs on this chip even when it is soldered down.
***************************************************************************************/
static bool _probe_pn532(uint8_t *ic, uint8_t *ver, uint8_t *rev) {
    launcherGpioOutput(TE_PN532_RST);
    launcherGpioWrite(TE_PN532_RST, HIGH);
    launcherGpioInputPullup(TE_PN532_IRQ);
    Wire.setClock(100000);

    // GetFirmwareVersion frame: preamble, len=2, TFI=0xD4, cmd=0x02, checksum, postamble
    static const uint8_t frame[] = {0x00, 0x00, 0xFF, 0x02, 0xFE, 0xD4, 0x02, 0x2A, 0x00};
    Wire.beginTransmission(TE_PN532_ADDRESS);
    Wire.write(frame, sizeof(frame));
    if (Wire.endTransmission() != 0) return false;

    // PN532 over I2C delivers the command ACK frame first (IRQ falls, read 7
    // bytes: 01 00 00 FF 00 FF 00), then the response frame behind a second
    // IRQ fall. Listening only once ever sees the ACK, never the response.
    auto waitIrq = [](bool wantLow, uint32_t timeoutMs) {
        uint32_t start = launcherMillis();
        while ((launcherGpioRead(TE_PN532_IRQ) == LOW) != wantLow) {
            if (launcherMillis() - start > timeoutMs) return false;
            launcherDelayMs(1);
        }
        return true;
    };

    if (!waitIrq(true, 150)) return false;
    uint8_t ack[7] = {0};
    if (Wire.requestFrom(TE_PN532_ADDRESS, sizeof(ack)) != sizeof(ack)) return false;
    for (size_t i = 0; i < sizeof(ack) && Wire.available(); i++) ack[i] = Wire.read();
    if (ack[0] != 0x01 || ack[3] != 0xFF || ack[4] != 0x00 || ack[5] != 0xFF) return false;

    if (!waitIrq(false, 50) || !waitIrq(true, 150)) return false;

    // ready byte + header + D5 03 IC VER REV SUPPORT + checksum/postamble = 14
    uint8_t resp[14] = {0};
    if (Wire.requestFrom(TE_PN532_ADDRESS, sizeof(resp)) < 8) return false;
    for (size_t i = 0; i < sizeof(resp) && Wire.available(); i++) resp[i] = Wire.read();

    if (resp[0] != 0x01 || resp[6] != 0xD5 || resp[7] != 0x03) return false;
    *ic = resp[8];
    *ver = resp[9];
    *rev = resp[10];
    return true;
}

/***************************************************************************************
** Function name: _setup_gpio()
** Description:   initial setup for the device
***************************************************************************************/
void _setup_gpio() {
    _detect_variant();

    launcherGpioOutput(pinPowerOn);
    launcherGpioWrite(pinPowerOn, HIGH);

    if (tEmbed == T_EMBED_CC1101) {
        // The CC1101 board has an antenna circuit tuned per frequency band,
        // switched by SW0 and SW1. Parked low here; the installed app that
        // owns the radio selects the band.
        launcherGpioOutput(47); // antenna circuit
        launcherGpioOutput(48); // antenna circuit
        launcherGpioWrite(47, LOW);
        launcherGpioWrite(48, LOW);

        // Keep the decorative/extra hardware inert until an app claims it:
        // the 8x WS2812 chain dark and the IR LED off.
        launcherGpioOutput(TE_WS2812_PIN);
        launcherGpioWrite(TE_WS2812_PIN, LOW);
        launcherGpioOutput(TE_IR_TX_PIN);
        launcherGpioWrite(TE_IR_TX_PIN, LOW);

        // Chip Select CC1101, SD and TFT to HIGH State to fix SD initialization
        launcherGpioOutput(12);             // CC1101
        launcherGpioWrite(12, HIGH);        // CC1101
        launcherGpioOutput(TFT_CS);         // display
        launcherGpioWrite(TFT_CS, HIGH);    // display
        launcherGpioOutput(SDCARD_CS);      // SDCard
        launcherGpioWrite(SDCARD_CS, HIGH); // SDCard
        launcherGpioOutput(TE_NRF24_CS); // nrf24, Plus only
        launcherGpioWrite(TE_NRF24_CS, HIGH);
        launcherGpioOutput(TE_NRF24_CE);
        launcherGpioWrite(TE_NRF24_CE, LOW);

        // Wire is already up: _detect_variant() started it to find this chip.
        DevicePmic pmicCfg{TE_I2C_SDA, TE_I2C_SCL, TE_BQ25896_ADDRESS};

        if (!hal_pmic_init(pmicCfg, 3250, TE_CHARGE_CURRENT_MA)) {
            launcherConsolePrintln("PMIC: Failed starting BQ25896");
        }

        DeviceGauge gaugeCfg{};
        gaugeCfg.design_capacity_mah = BATTERY_DESIGN_CAPACITY;
        hal_gauge_init(gaugeCfg);

        // Boot-time raw dump of the BQ27220 (0x55): the same registers the
        // HAL reads at runtime, so a dead/absent gauge shows up here instead
        // of as a silent 0% on screen. DesignCapacity 0x3C, Voltage 0x08,
        // BatteryStatus 0x0A, StateOfCharge 0x2C, Temperature 0x06 (0.1 K).
        {
            auto gaugeWord = [](uint8_t reg) -> int {
                Wire.beginTransmission(0x55);
                Wire.write(reg);
                if (Wire.endTransmission(false) != 0) return -1;
                if (Wire.requestFrom(0x55, 2) != 2) return -1;
                int lo = Wire.read(), hi = Wire.read();
                return lo < 0 || hi < 0 ? -1 : lo | hi << 8;
            };
            launcherConsolePrintf(
                "GAUGE design=%d volt=%d soc=%d status=0x%04X temp=%d\n", gaugeWord(0x3C), gaugeWord(0x08),
                gaugeWord(0x2C), gaugeWord(0x0A), gaugeWord(0x06)
            );
        }

        // PN532 (NFC) sits on this same I2C bus on CC1101 and Plus boards.
        // Launcher never talks to it beyond this; installed apps own it.
        uint8_t pnIc = 0, pnVer = 0, pnRev = 0;
        if (_probe_pn532(&pnIc, &pnVer, &pnRev)) {
            launcherConsolePrintf("PN532: present (IC 0x%02X fw %d.%d)\n", pnIc, pnVer, pnRev);
        } else {
            launcherConsolePrintln("PN532: no response");
        }

        // Plus boards carry the nRF24L01. ota_tag deliberately stays
        // "t-embed-cc1101": firmware for this hardware is published under
        // that catalog tag, Plus included.
        tEmbedPlus = _probe_nrf24();
        if (tEmbedPlus) {
            device_name = "Lilygo T-Embed CC1101 Plus";
            launcherConsolePrintln("Board: T-Embed CC1101 Plus (nRF24L01 detected)");
        }
    }

    hal_encoder_init(encoderCfg());
}

void _setBrightness(uint8_t brightval) { hal_bright_set(pinBacklight, brightval); }

int getBattery() {
    if (tEmbed == T_EMBED_CC1101) { return hal_gauge_get_percent(); }

    // Plain T-Embed: no gauge, just a 1:2 divider on an ADC.
    static bool adcInitialized = false;
    if (!adcInitialized) {
        launcherGpioInput(TE_PLAIN_BAT_PIN);
        adcInitialized = true;
    }
    float actualVoltage = (float)analogReadMilliVolts(TE_PLAIN_BAT_PIN) * 2.0f;
    const float MIN_VOLTAGE = 3300.0f;
    const float MAX_VOLTAGE = 4150.0f;
    float percent = ((actualVoltage - MIN_VOLTAGE) / (MAX_VOLTAGE - (MIN_VOLTAGE + 50.0f))) * 100.0f;
    if (percent < 1) percent = 1;
    if (percent > 100) percent = 100;
    return (int)percent;
}

// UI semantics are "on external power": the BQ25896 reports DONE as charging
// (full battery, still plugged), while the gauge's CHGING bit clears at 100%
// and would read "on battery" with the USB cable attached.
bool isCharging() { return tEmbed == T_EMBED_CC1101 ? hal_pmic_is_charging() : false; }

void InputHandler(void) { hal_encoder_poll(encoderCfg()); }

void powerOff() {
    if (tEmbed == T_EMBED_PLAIN) {
        launcherGpioWrite(pinPowerOn, LOW);
        esp_sleep_enable_ext0_wakeup(pinWakeup, LOW);
        esp_deep_sleep_start();
        return;
    }

    options = {
        {"Deep Sleep",
         []() {
             launcherGpioWrite(pinPowerOn, LOW);
             esp_sleep_enable_ext0_wakeup(pinWakeup, LOW);
             esp_deep_sleep_start();
         }                                           },
        {"Power Off",
         []() {
             displayMsg("Connect to USB to pwr on");
             for (int i = 3; i > 0; i--) {
                 displayRedStripe("Shutting down in " + String(i));
                 launcherDelayMs(1000);
             }
             hal_pmic_shutdown();
             tft->fillScreen(BLACK);
             displayRedStripe("Unplug USB to power off");
             while (true) launcherDelayMs(100);
         }                                           },
        {"Main Menu",  [=]() { returnToMenu = true; }},
    };
    loopOptions(options);
}

void checkReboot() {
    // Only the CC1101 board has a button to hold.
    if (pinBack < 0) return;

    int countDown;
    /* Long press power off */
    if (launcherGpioRead(pinBack) == BTN_ACT) {
        vTaskSuspend(xHandle);
        uint32_t time_count = launcherMillis();
        while (launcherGpioRead(pinBack) == BTN_ACT) {
            // Display poweroff bar only if holding button
            if (launcherMillis() - time_count > 500) {
                tft->setTextSize(1);
                tft->setTextColor(FGCOLOR, BGCOLOR);
                countDown = (launcherMillis() - time_count) / 1000 + 1;
                if (countDown < 4)
                    tft->drawCentreString("DeepSleep in " + String(countDown) + "/3", tftWidth / 2, 12, 1);
                else {
                    tft->fillScreen(BGCOLOR);
                    while (launcherGpioRead(pinBack) == BTN_ACT) launcherDelayMs(10);
                    launcherDelayMs(1000);
                    launcherGpioWrite(pinPowerOn, LOW);
                    esp_sleep_enable_ext0_wakeup(pinWakeup, LOW);
                    esp_deep_sleep_start();
                }
                launcherDelayMs(10);
            }
        }
        vTaskResume(xHandle);

        // Clear text after releasing the button
        launcherDelayMs(30);
        if (launcherMillis() - time_count > 500)
            tft->fillRect(tftWidth / 2 - 9 * LW, 12, 18 * LW, LH * _fp, BGCOLOR);
    }
}
