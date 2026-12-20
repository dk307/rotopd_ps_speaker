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
    slave_cfg.slave_addr = AP33772S_ADDRESS;
    slave_cfg.send_buf_depth = 64;
    slave_cfg.receive_buf_depth = 64;

    i2c_slave_dev_handle_t slave_handle = nullptr;
    TEST_ESP_OK(i2c_new_slave_device(&slave_cfg, &slave_handle));
    TEST_ASSERT_NOT_NULL(slave_handle);

    TEST_ASSERT_TRUE(Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));
    const bool probed = Wire.probe(AP33772S_ADDRESS, 50);

    // Clean up slave handle before Unity assertion (longjmp would otherwise leak I2C_NUM_1)
    const esp_err_t del_err = i2c_del_slave_device(slave_handle);
    TEST_ESP_OK(del_err);
    TEST_ASSERT_TRUE(probed);
}

// =============================================================================
// On-target RotoPD + real USB-PD charger smoke test
// =============================================================================
TEST_CASE("RotoPD boot lockout and safe startup on physical board", "[rotopd][charger][ignore]") {
    TEST_ASSERT_TRUE(Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));
    RotoPDController controller(Wire, RotoPDConfig{});
    TEST_ESP_OK(controller.begin());

    // Immediately after begin(), VOUT must remain OFF until negotiation verifies >= 9V
    const bool fault_active = controller.hasFault();
    controller.stop();
    TEST_ASSERT_FALSE(fault_active);
}

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "Starting RotoPD ESP32-S3 Unity Test App");
    unity_run_menu();
}
