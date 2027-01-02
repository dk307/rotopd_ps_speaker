#include <array>

#include "unity.h"
#include "driver/i2c_master.h"
#include "driver/i2c_slave.h"
#include "driver/gpio.h"
#include "esp_log.h"

#include "AP33772S.h"
#include "PowerNegotiator.h"
#include "RotoPDController.h"
#include "Wire.h"

namespace {

constexpr const char *TAG = "ROTOPD_TEST";

// Optional loopback bench wiring for I2C_NUM_1 slave <-> I2C_NUM_0 master
constexpr i2c_port_t kLoopbackSlavePort = I2C_NUM_1;
constexpr gpio_num_t kLoopbackSdaGpio   = GPIO_NUM_4;
constexpr gpio_num_t kLoopbackSclGpio   = GPIO_NUM_5;
// Distinct address so a connected real AP33772S (0x52) cannot satisfy the loopback probe
constexpr uint8_t    kLoopbackSlaveAddr = 0x53;

// Enforce Safety Invariant #1 immediately on cold boot before entering the interactive menu.
// If no RotoPD board is attached (bare ESP32-S3 unit test bench), log and continue.
void applyColdBootLockoutIfPresent() {
    if (!Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ)) {
        ESP_LOGW(TAG, "Cold-boot lockout skipped: I2C bus init failed.");
        return;
    }
    if (!Wire.probe(AP33772S_ADDRESS, 20)) {
        ESP_LOGI(TAG, "No AP33772S detected at 0x%02X; running standalone unit tests.", AP33772S_ADDRESS);
        return;
    }
    constexpr uint8_t kSystemForceVoutOff = 0x11;
    const std::array<uint8_t, 2> sys_off{CMD_SYSTEM, kSystemForceVoutOff};
    const bool sys_ok = Wire.writeBytes(AP33772S_ADDRESS, sys_off);
    AP33772S pd(Wire);
    const bool vsel_ok = pd.setVSELMIN(ROTOPD_MIN_VOLTAGE_MV);
    const auto sys_rb = pd.tryReadSystem();
    const auto vsel_rb = pd.tryReadVSELMIN();
    // Verify writable VOUTCTL bits [1:0] == 01 (Force VOUT OFF); bit 4 is read-only CMDVER
    const bool verified = sys_ok && vsel_ok &&
                          sys_rb.has_value() && ((*sys_rb & 0x03u) == 0x01u) &&
                          vsel_rb.has_value() && (*vsel_rb == ROTOPD_MIN_VOLTAGE_MV);
    if (verified) {
        ESP_LOGI(TAG, "Cold-boot safety lockout verified: VOUT=OFF (0x11), VSELMIN=%lu mV.",
                 static_cast<unsigned long>(*vsel_rb));
    } else {
        ESP_LOGE(TAG, "Cold-boot lockout verification failed (CMD_SYSTEM=0x%02X, VSELMIN=%lu mV)! Halting.",
                 sys_rb.value_or(0xFF), static_cast<unsigned long>(vsel_rb.value_or(0)));
        abort();
    }
}

} // namespace

// =============================================================================
// Single-board unit tests (no external hardware required)
// =============================================================================
TEST_CASE("AP33772S current quantization and 5A bin clamping", "[rotopd][unit]") {
    TEST_ASSERT_EQUAL_UINT32(1'000u, AP33772S::quantizeCurrentMa(0));
    TEST_ASSERT_EQUAL_UINT32(1'000u, AP33772S::quantizeCurrentMa(1'249));
    TEST_ASSERT_EQUAL_UINT32(1'250u, AP33772S::quantizeCurrentMa(1'250));
    TEST_ASSERT_EQUAL_UINT32(4'500u, AP33772S::quantizeCurrentMa(4'999));
    TEST_ASSERT_EQUAL_UINT32(5'000u, AP33772S::quantizeCurrentMa(5'000));
    TEST_ASSERT_EQUAL_INT(15, AP33772S::currentBinFromMa(5'000));
    TEST_ASSERT_EQUAL_INT(-1, AP33772S::currentBinFromMa(5'001));
    TEST_ASSERT_TRUE(AP33772S::isIreqInBin(5'000, 5'000));
    TEST_ASSERT_FALSE(AP33772S::isIreqInBin(4'900, 5'000));
}

TEST_CASE("PowerNegotiator safe current derating honors power ceiling", "[rotopd][unit]") {
    AP33772S pd(Wire);
    NegotiationConfig cfg{};
    cfg.max_current_ma = 5'000;
    cfg.max_power_w = 60;
    PowerNegotiator nego(pd, cfg);

    TEST_ASSERT_EQUAL_UINT32(2'500u, nego.calculateSafeCurrent(24'000, 5'000));
    TEST_ASSERT_EQUAL_UINT32(3'000u, nego.calculateSafeCurrent(20'000, 5'000));
    TEST_ASSERT_EQUAL_UINT32(2'000u, nego.calculateSafeCurrent(20'000, 2'000));
}

// =============================================================================
// Bench loopback test (requires 3 jumper wires between I2C_NUM_0 and I2C_NUM_1)
// =============================================================================
TEST_CASE("I2C_NUM_1 slave loopback responds to master probe", "[rotopd][loopback][ignore]") {
    i2c_slave_config_t slave_cfg{};
    slave_cfg.i2c_port = kLoopbackSlavePort;
    slave_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    slave_cfg.scl_io_num = kLoopbackSclGpio;
    slave_cfg.sda_io_num = kLoopbackSdaGpio;
    slave_cfg.slave_addr = kLoopbackSlaveAddr;
    slave_cfg.send_buf_depth = 64;
    slave_cfg.receive_buf_depth = 64;

    i2c_slave_dev_handle_t slave_handle = nullptr;
    TEST_ESP_OK(i2c_new_slave_device(&slave_cfg, &slave_handle));
    TEST_ASSERT_NOT_NULL(slave_handle);

    const bool wire_ok = Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ);
    const bool probed = wire_ok ? Wire.probe(kLoopbackSlaveAddr, 50) : false;

    // Release slave handle before any Unity assertion (longjmp would otherwise leak I2C_NUM_1)
    const esp_err_t del_err = i2c_del_slave_device(slave_handle);
    TEST_ESP_OK(del_err);
    TEST_ASSERT_TRUE(wire_ok);
    TEST_ASSERT_TRUE(probed);
}

// =============================================================================
// On-target RotoPD + real USB-PD charger smoke test
// =============================================================================
TEST_CASE("RotoPD boot lockout and safe startup on physical board", "[rotopd][charger][ignore]") {
    TEST_ASSERT_TRUE(Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));
    RotoPDController controller(Wire, RotoPDConfig{});
    TEST_ESP_OK(controller.begin());

    const bool fault_before_stop = controller.hasFault();
    controller.stop();
    const bool fault_after_stop = controller.hasFault();
    const bool output_after_stop = controller.isOutputEnabled();

    TEST_ASSERT_FALSE(fault_before_stop);
    TEST_ASSERT_FALSE(fault_after_stop);
    TEST_ASSERT_FALSE(output_after_stop);
}

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "Starting RotoPD ESP32-S3 Unity Test App");
    applyColdBootLockoutIfPresent();
    unity_run_menu();
}
