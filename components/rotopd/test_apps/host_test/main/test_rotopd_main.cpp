#include <atomic>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include "unity.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "AP33772S.h"
#include "PowerNegotiator.h"
#include "RotoPDController.h"
#include "StatusLedPolicy.h"
#include "UartProtocol.h"
#include "Wire.h"
#include "ap33772s_mock.h"

namespace {

// =============================================================================
// Compile-time invariants: AP33772S current quantization & bin spans
// =============================================================================
static_assert(AP33772S::quantizeCurrentMa(0) == 1'000u);
static_assert(AP33772S::quantizeCurrentMa(700) == 1'000u);
static_assert(AP33772S::quantizeCurrentMa(1'249) == 1'000u);
static_assert(AP33772S::quantizeCurrentMa(1'250) == 1'250u);
static_assert(AP33772S::quantizeCurrentMa(3'000) == 3'000u);
static_assert(AP33772S::quantizeCurrentMa(3'249) == 3'000u);
static_assert(AP33772S::quantizeCurrentMa(3'250) == 3'250u);
static_assert(AP33772S::quantizeCurrentMa(4'499) == 4'250u);
static_assert(AP33772S::quantizeCurrentMa(4'500) == 4'500u);
static_assert(AP33772S::quantizeCurrentMa(4'999) == 4'500u);
static_assert(AP33772S::quantizeCurrentMa(5'000) == 5'000u);

static_assert(AP33772S::isIreqInBin(700, 700));
static_assert(AP33772S::isIreqInBin(1'240, 1'000));
static_assert(!AP33772S::isIreqInBin(0, 700));
static_assert(!AP33772S::isIreqInBin(1'250, 700));
static_assert(AP33772S::isIreqInBin(3'000, 3'000));
static_assert(AP33772S::isIreqInBin(3'240, 3'000));
static_assert(!AP33772S::isIreqInBin(3'250, 3'000));
static_assert(AP33772S::isIreqInBin(4'800, 4'800));
static_assert(AP33772S::isIreqInBin(4'990, 4'500));
static_assert(!AP33772S::isIreqInBin(5'000, 4'500));
static_assert(AP33772S::isIreqInBin(5'000, 5'000));
static_assert(AP33772S::isIreqInBin(4'950, 5'000));
static_assert(!AP33772S::isIreqInBin(4'900, 5'000));

constexpr auto makePdo = Ap33772sMock::makePdo;

TwoWire &mockWire() {
    static bool s_started = false;
    if (!s_started) {
        TEST_ASSERT_TRUE(Wire.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));
        s_started = true;
    }
    return Wire;
}

} // namespace

// Longjmp-safe controller fixture: if a TEST_ASSERT_* fails mid-test via Unity longjmp(),
// tearDown() stops and destroys the controller so background FreeRTOS tasks never outlive it.
std::unique_ptr<RotoPDController> s_test_ctrl;

RotoPDController &createTestController(TwoWire &wire, const RotoPDConfig &cfg) {
    if (s_test_ctrl) {
        s_test_ctrl->stop();
        s_test_ctrl.reset();
    }
    s_test_ctrl = std::make_unique<RotoPDController>(wire, cfg);
    return *s_test_ctrl;
}

void destroyTestController() {
    if (s_test_ctrl) {
        s_test_ctrl->stop();
        s_test_ctrl.reset();
    }
}

void setUp(void) {
    Ap33772sMock::instance().reset();
    (void)mockWire();
}

void tearDown(void) {
    destroyTestController();
    Ap33772sMock::instance().setWriteCallback(nullptr);
}

// =============================================================================
// 1. AP33772S Driver Tests
// =============================================================================
static void test_ap33772s_pdo_parsing_detect_and_vmin(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());

    mock.setPdoRaw(1, makePdo(false, false, 8,  0, 50));   // DETECT=0 -> ignored
    mock.setPdoRaw(2, makePdo(true,  false, 8,  0, 90));   // 9V Fixed @ 3A
    mock.setPdoRaw(3, makePdo(true,  true,  8,  0, 210));  // reserved vmin=0 -> rejected
    mock.setPdoRaw(4, makePdo(true,  true,  8,  3, 210));  // reserved vmin=3 -> rejected
    mock.setPdoRaw(5, makePdo(true,  true,  8,  1, 210));  // 3.3-21V PPS @ 3A
    mock.setPdoRaw(6, makePdo(true,  true,  15, 2, 110));  // 5-11V PPS @ 5A
    mock.setPdoRaw(8, makePdo(true,  true,  15, 2, 140));  // 20-28V EPR AVS @ 5A
    mock.setPdoRaw(9, makePdo(true,  true,  15, 2, 90));   // max < min -> rejected

    TEST_ASSERT_TRUE(pd.readSourceCapabilities());
    TEST_ASSERT_FALSE(pd.getPDOEntry(1).has_value());

    const auto p2 = pd.getPDOEntry(2);
    TEST_ASSERT_TRUE(p2.has_value());
    TEST_ASSERT_EQUAL_UINT32(9'000, p2->max_mv);
    TEST_ASSERT_EQUAL_UINT32(3'000, p2->max_ma);
    TEST_ASSERT_FALSE(p2->is_apdo);

    TEST_ASSERT_FALSE(pd.getPDOEntry(3).has_value());
    TEST_ASSERT_FALSE(pd.getPDOEntry(4).has_value());

    const auto p5 = pd.getPDOEntry(5);
    TEST_ASSERT_TRUE(p5.has_value());
    TEST_ASSERT_EQUAL_UINT32(3'300, p5->min_mv);
    TEST_ASSERT_EQUAL_UINT32(21'000, p5->max_mv);
    TEST_ASSERT_TRUE(p5->is_apdo);

    const auto p6 = pd.getPDOEntry(6);
    TEST_ASSERT_TRUE(p6.has_value());
    TEST_ASSERT_EQUAL_UINT32(5'000, p6->min_mv);
    TEST_ASSERT_EQUAL_UINT32(5'000, p6->max_ma);

    const auto p8 = pd.getPDOEntry(8);
    TEST_ASSERT_TRUE(p8.has_value());
    TEST_ASSERT_TRUE(p8->is_epr);
    TEST_ASSERT_EQUAL_UINT32(20'000, p8->min_mv);
    TEST_ASSERT_EQUAL_UINT32(28'000, p8->max_mv);
    TEST_ASSERT_EQUAL_UINT32(5'000, p8->max_ma);

    TEST_ASSERT_FALSE(pd.getPDOEntry(9).has_value());
    TEST_ASSERT_EQUAL_INT(7, pd.getNumPDO());
}

static void test_ap33772s_voltage_envelope_and_5a_clamp(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());

    mock.setPdoRaw(1, makePdo(true, false, 8,  0, 50));   // 5V Fixed (below 9V)
    mock.setPdoRaw(2, makePdo(true, false, 15, 0, 200));  // 20V Fixed @ 5A
    mock.setPdoRaw(5, makePdo(true, true,  15, 1, 210));  // 3.3-21V PPS @ 5A
    mock.setPdoRaw(8, makePdo(true, true,  15, 1, 140));  // 15-28V EPR AVS @ 5A
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());

    // Fixed below 9V rejected
    TEST_ASSERT_FALSE(pd.setFixPDO(1, 3'000));
    // Fixed 20V @ 5A allowed, and CURRENT_SEL must be 15 (0x0F), NEVER 0
    TEST_ASSERT_TRUE(pd.setFixPDO(2, 5'000));
    const uint16_t req_fix = mock.lastReqMsg();
    TEST_ASSERT_EQUAL_UINT16(0x0F, (req_fix >> 8) & 0x0F);

    // PPS out-of-envelope rejected
    TEST_ASSERT_FALSE(pd.setPPSPDO(5, 8'900, 3'000));
    TEST_ASSERT_FALSE(pd.setPPSPDO(5, 24'100, 3'000));
    TEST_ASSERT_TRUE(pd.setPPSPDO(5, 21'000, 5'000));

    // AVS out-of-envelope rejected
    TEST_ASSERT_FALSE(pd.setAVSPDO(8, 8'000, 5'000));
    TEST_ASSERT_FALSE(pd.setAVSPDO(8, 28'000, 5'000));
    TEST_ASSERT_TRUE(pd.setAVSPDO(8, 24'000, 5'000));
    const uint16_t req_avs = mock.lastReqMsg();
    TEST_ASSERT_EQUAL_UINT16(0x0F, (req_avs >> 8) & 0x0F);
    TEST_ASSERT_EQUAL_UINT16(120, req_avs & 0xFF); // EPR AVS: 24000 / 200 mV = 120
}

static void test_ap33772s_adc_and_status_clear_on_read(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());

    mock.setVoltageMv(24'000);
    mock.setVreqMv(24'000);
    mock.setCurrentMa(2'400);
    mock.setIreqMa(5'000);
    mock.setTempC(42);
    mock.setStatus(std::to_underlying(Ap33772Mask::Ocp));

    const auto vbus = pd.tryReadVoltage();
    const auto vreq = pd.tryReadVREQ();
    const auto curr = pd.tryReadCurrent();
    const auto ireq = pd.tryReadIREQ();
    const auto temp = pd.tryReadTemp();
    TEST_ASSERT_TRUE(vbus.has_value());
    TEST_ASSERT_TRUE(vreq.has_value());
    TEST_ASSERT_TRUE(curr.has_value());
    TEST_ASSERT_TRUE(ireq.has_value());
    TEST_ASSERT_TRUE(temp.has_value());
    TEST_ASSERT_EQUAL_UINT32(24'000, *vbus);
    TEST_ASSERT_EQUAL_UINT32(24'000, *vreq);
    TEST_ASSERT_EQUAL_UINT32(2'400, *curr);
    TEST_ASSERT_EQUAL_UINT32(5'000, *ireq);
    TEST_ASSERT_EQUAL_INT(42, *temp);

    // First read returns OCP flag, second read sees cleared STATUS (0)
    std::array<uint8_t, 1> cmd{CMD_STATUS};
    std::array<uint8_t, 1> status{0};
    TEST_ASSERT_TRUE(mockWire().writeRead(AP33772S_ADDRESS, cmd, status, true));
    TEST_ASSERT_EQUAL_HEX8(std::to_underlying(Ap33772Mask::Ocp), status[0]);
    TEST_ASSERT_TRUE(mockWire().writeRead(AP33772S_ADDRESS, cmd, status, true));
    TEST_ASSERT_EQUAL_HEX8(0x00, status[0]);
}

// =============================================================================
// 2. TwoWire Bus Recovery Tests
// =============================================================================
static void test_wire_transient_failure_recovers_bus(void) {
    auto &mock = Ap33772sMock::instance();
    mock.setTempC(37);
    mock.setFailNextReceive(1); // Transient timeout on first attempt

    std::array<uint8_t, 1> tx{CMD_TEMP};
    std::array<uint8_t, 1> rx{0};
    TEST_ASSERT_TRUE(mockWire().writeRead(AP33772S_ADDRESS, tx, rx, true));
    TEST_ASSERT_EQUAL_UINT8(37, rx[0]);
    TEST_ASSERT_EQUAL_INT(1, mock.busResetCount());
}

static void test_wire_no_retry_resets_bus_without_retrying(void) {
    auto &mock = Ap33772sMock::instance();
    mock.setFailNextReceive(1);

    std::array<uint8_t, 1> tx{CMD_TEMP};
    std::array<uint8_t, 1> rx{0};
    TEST_ASSERT_FALSE(mockWire().writeRead(AP33772S_ADDRESS, tx, rx, false));
    // allow_retry=false still resets the wedged bus once, while skipping the second I2C attempt
    TEST_ASSERT_EQUAL_INT(1, mock.busResetCount());
    TEST_ASSERT_EQUAL_INT(1, mock.receiveCount());
}

// =============================================================================
// 3. PowerNegotiator Ranking & Settling Tests
// =============================================================================
static void test_negotiator_candidate_ranking_and_tiebreak(void) {
    auto &mock = Ap33772sMock::instance();
    mock.loadStandardCharger();

    AP33772S pd(mockWire());
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());

    PowerNegotiator nego(pd);
    const auto list = nego.buildCandidateList();
    TEST_ASSERT_EQUAL_UINT32(5, static_cast<uint32_t>(list.count)); // 24V AVS, 21V PPS, 20V Fixed, 15V Fixed, 9V Fixed
    TEST_ASSERT_EQUAL_UINT32(24'000, list.items[0].target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(21'000, list.items[1].target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(20'000, list.items[2].target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(15'000, list.items[3].target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(9'000,  list.items[4].target_voltage_mv);

    // At 15V target, 15V @ 5A EPR AVS beats 15V @ 3A Fixed on current desc
    NegotiationConfig cfg{};
    cfg.target_voltage_mv = 15'000;
    nego.setConfig(cfg);
    const auto best15 = nego.selectBestCandidate();
    TEST_ASSERT_TRUE(best15.has_value());
    TEST_ASSERT_EQUAL_UINT32(15'000, best15->target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(5'000, best15->target_current_ma);
    TEST_ASSERT_TRUE(best15->entry.is_epr);

    // At 20V @ 5A tie, Fixed PDO #4 beats EPR AVS PDO #8
    cfg.target_voltage_mv = 20'000;
    nego.setConfig(cfg);
    const auto best20 = nego.selectBestCandidate();
    TEST_ASSERT_TRUE(best20.has_value());
    TEST_ASSERT_EQUAL_UINT32(20'000, best20->target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(5'000, best20->target_current_ma);
    TEST_ASSERT_FALSE(best20->entry.is_apdo);
}

static void test_negotiator_9v_margin_and_uvp_rejection(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());
    mock.setPdoRaw(2, makePdo(true, false, 8, 0, 90)); // 9V @ 3A Fixed
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());

    std::atomic<bool> avs{false}, ready{false}, fault{false};
    PowerNegotiator nego(pd);

    // 9.0V -5% (8560 mV >= 8300 mV UVP cutoff) -> succeeds
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1);
            mock.setVreqMv(9'000);
            mock.setIreqMa(3'000);
            mock.setVoltageMv(8'560);
            xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::Ready), eSetBits);
        }
    });
    TEST_ASSERT_TRUE(nego.negotiate(avs, ready, fault, false, true));
    TEST_ASSERT_TRUE(nego.getActiveContract().valid);
    TEST_ASSERT_EQUAL_UINT32(9'000, nego.getActiveContract().voltage_mv);

    // Below live ADC UVP cutoff (8160 mV < 8300 mV) -> rejected
    ready.store(false);
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1);
            mock.setVreqMv(9'000);
            mock.setIreqMa(3'000);
            mock.setVoltageMv(8'160);
        }
    });
    TEST_ASSERT_FALSE(nego.negotiate(avs, ready, fault, false, true));
}

static void test_negotiator_fallback_when_top_candidate_rejected(void) {
    auto &mock = Ap33772sMock::instance();
    mock.loadStandardCharger();
    AP33772S pd(mockWire());
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());

    std::atomic<bool> avs{false}, ready{false}, fault{false};
    PowerNegotiator nego(pd);

    int req_count = 0;
    mock.setWriteCallback([&mock, &req_count](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            ++req_count;
            if (req_count == 1) {
                // Reject 24V EPR AVS
                mock.setMsgResult(2);
            } else {
                // Accept fallback 21V PPS
                mock.setMsgResult(1);
                mock.setVreqMv(21'000);
                mock.setIreqMa(3'000);
                mock.setVoltageMv(21'040);
                xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::Ready), eSetBits);
            }
        }
    });

    TEST_ASSERT_TRUE(nego.negotiate(avs, ready, fault, false, true));
    TEST_ASSERT_EQUAL_INT(2, req_count);
    TEST_ASSERT_FALSE(avs.load());
    TEST_ASSERT_TRUE(pd.isPPSActive());
}

// =============================================================================
// 4. RotoPDController Integration (Real FreeRTOS Tasks + GPIO ISR)
// =============================================================================
static void test_controller_boot_lockout_isr_and_fault_isolation(void) {
    auto &mock = Ap33772sMock::instance();
    mock.loadStandardCharger();
    mock.setVoltageMv(24'000);
    mock.setVreqMv(24'000);
    mock.setCurrentMa(1'000);
    mock.setIreqMa(5'000);
    mock.setTempC(35);

    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1);
            mock.setVreqMv(24'000);
            mock.setIreqMa(5'000);
            mock.setVoltageMv(24'000);
            mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ready));
        }
    });

    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 200;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);

    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());

    // 1. Synchronous startup safety lockout
    TEST_ASSERT_EQUAL_HEX8(0x11, mock.lastSystemWrite());
    TEST_ASSERT_EQUAL_UINT8(45, mock.getReg8(CMD_VSELMIN)); // 9000 / 200 = 45

    // 2. Active-HIGH GPIO ISR configured on GPIO12 with pull-down
    TEST_ASSERT_EQUAL_INT(1, mock.gpioIsrConfigured());
    TEST_ASSERT_EQUAL_INT(ROTOPD_INT_GPIO, mock.gpioIsrPin());
    TEST_ASSERT_EQUAL_INT(GPIO_INTR_POSEDGE, mock.lastGpioConfig().intr_type);
    TEST_ASSERT_EQUAL_INT(GPIO_PULLDOWN_ENABLE, mock.lastGpioConfig().pull_down_en);

    // 3. Deliver NEWPDO via real GPIO ISR -> controller negotiates 24V
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::NewPdo));
    for (int i = 0; i < 40 && !ctrl.isOutputEnabled(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    TEST_ASSERT_TRUE(ctrl.isNegotiationReady());
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());
    TEST_ASSERT_TRUE(ctrl.isAVSActive());
    TEST_ASSERT_FALSE(ctrl.hasFault());

    // 4. Inject hardware OCP fault via real GPIO ISR -> immediate isolation & latch
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ocp));
    for (int i = 0; i < 40 && !ctrl.hasFault(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    TEST_ASSERT_TRUE(ctrl.hasFault());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
    TEST_ASSERT_EQUAL_HEX8(0x11, mock.getReg8(CMD_SYSTEM));

    // Must refuse to re-energize while fault is latched
    TEST_ASSERT_FALSE(ctrl.setOutput(true));

    // 5. Clean race-free teardown
    ctrl.stop();
}

static void test_controller_pre_energization_dual_gate(void) {
    auto &mock = Ap33772sMock::instance();
    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 500;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);

    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());

    // VREQ = 5V (below 9V) -> refused before touching VOUT
    mock.setVreqMv(5'000);
    mock.setVoltageMv(5'000);
    TEST_ASSERT_FALSE(ctrl.setOutput(true));

    // VREQ = 24V, live ADC = 26V (over 25.5V OVP) -> refused before touching VOUT
    mock.setVreqMv(24'000);
    mock.setVoltageMv(26'000);
    TEST_ASSERT_FALSE(ctrl.setOutput(true));

    // VREQ = 24V, live ADC = 24V -> allowed
    mock.setVreqMv(24'000);
    mock.setVoltageMv(24'000);
    TEST_ASSERT_TRUE(ctrl.setOutput(true));
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());

    // VREQ = 24V, live ADC = 5V (mismatch/UVP) -> post-enable trip isolates & latches fault
    TEST_ASSERT_TRUE(ctrl.setOutput(false));
    mock.setVreqMv(24'000);
    mock.setVoltageMv(5'000);
    TEST_ASSERT_FALSE(ctrl.setOutput(true));
    TEST_ASSERT_TRUE(ctrl.hasFault());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    ctrl.stop();
}

static void test_controller_ovp_and_otp_fault_latch(void) {
    // OVP via GPIO ISR
    {
        auto &mock = Ap33772sMock::instance();
        mock.reset();
        RotoPDConfig cfg{};
        cfg.safety_core_id = tskNO_AFFINITY;
        cfg.app_core_id = tskNO_AFFINITY;
        cfg.telemetry_ms = 500;
        RotoPDController &ctrl = createTestController(mockWire(), cfg);
        TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());

        mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ovp));
        for (int i = 0; i < 40 && !ctrl.hasFault(); ++i) vTaskDelay(pdMS_TO_TICKS(10));
        TEST_ASSERT_TRUE(ctrl.hasFault());
        TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
        TEST_ASSERT_EQUAL_HEX8(0x11, mock.getReg8(CMD_SYSTEM));
        destroyTestController();
    }

    // OTP via GPIO ISR
    {
        auto &mock = Ap33772sMock::instance();
        mock.reset();
        RotoPDConfig cfg{};
        cfg.safety_core_id = tskNO_AFFINITY;
        cfg.app_core_id = tskNO_AFFINITY;
        cfg.telemetry_ms = 500;
        RotoPDController &ctrl = createTestController(mockWire(), cfg);
        TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());

        mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Otp));
        for (int i = 0; i < 40 && !ctrl.hasFault(); ++i) vTaskDelay(pdMS_TO_TICKS(10));
        TEST_ASSERT_TRUE(ctrl.hasFault());
        TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
        TEST_ASSERT_EQUAL_HEX8(0x11, mock.getReg8(CMD_SYSTEM));
        destroyTestController();
    }
}

static void test_negotiator_power_limit_derating(void) {
    AP33772S pd(mockWire());
    NegotiationConfig cfg{};
    cfg.max_current_ma = 5'000;
    cfg.max_power_w = 60;
    PowerNegotiator nego(pd, cfg);

    // At 24V with 60W ceiling -> 2500 mA
    TEST_ASSERT_EQUAL_UINT32(2'500, nego.calculateSafeCurrent(24'000, 5'000));
    // At 20V with 60W ceiling -> 3000 mA
    TEST_ASSERT_EQUAL_UINT32(3'000, nego.calculateSafeCurrent(20'000, 5'000));
    // At 20V if charger only advertises 2000 mA -> capped at 2000 mA
    TEST_ASSERT_EQUAL_UINT32(2'000, nego.calculateSafeCurrent(20'000, 2'000));
}

static void test_controller_uvp_only_trips_when_vout_on(void) {
    auto &mock = Ap33772sMock::instance();
    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 500;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);
    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());

    // UVP while VOUT is OFF must NOT latch a permanent fault
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Uvp));
    vTaskDelay(pdMS_TO_TICKS(50));
    TEST_ASSERT_FALSE(ctrl.hasFault());

    // Now energize VOUT at 24V
    mock.setVreqMv(24'000);
    mock.setVoltageMv(24'000);
    TEST_ASSERT_TRUE(ctrl.setOutput(true));

    // UVP while VOUT is ON MUST isolate & latch fault
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Uvp));
    for (int i = 0; i < 40 && !ctrl.hasFault(); ++i) vTaskDelay(pdMS_TO_TICKS(10));
    TEST_ASSERT_TRUE(ctrl.hasFault());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
    TEST_ASSERT_EQUAL_HEX8(0x11, mock.getReg8(CMD_SYSTEM));

    ctrl.stop();
}

// =============================================================================
// 5. Additional Coverage Tests (Wire, AP33772S, Negotiator, Controller)
// =============================================================================
static void test_wire_arduino_api_probe_and_scan(void) {
    auto &mock = Ap33772sMock::instance();
    TwoWire &w = mockWire();

    // Idempotent begin()
    TEST_ASSERT_TRUE(w.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));

    // Arduino-style write/read including double beginTransmission and null buffer guard
    mock.setTempC(49);
    w.beginTransmission(AP33772S_ADDRESS);
    w.beginTransmission(AP33772S_ADDRESS);
    TEST_ASSERT_EQUAL_UINT32(0, static_cast<uint32_t>(w.write(nullptr, 4)));
    TEST_ASSERT_EQUAL_UINT32(1, static_cast<uint32_t>(w.write(CMD_TEMP)));
    TEST_ASSERT_EQUAL_UINT8(0, w.endTransmission());

    TEST_ASSERT_EQUAL_UINT8(1, w.requestFrom(AP33772S_ADDRESS, 1));
    TEST_ASSERT_EQUAL_INT(1, w.available());
    TEST_ASSERT_EQUAL_INT(49, w.read());
    TEST_ASSERT_EQUAL_INT(-1, w.read());

    // Multi-byte write + span overload + oversized requestFrom clamp
    std::array<uint8_t, 2> payload{CMD_VSELMIN, 45};
    w.beginTransmission(AP33772S_ADDRESS);
    TEST_ASSERT_EQUAL_UINT32(2, static_cast<uint32_t>(w.write(payload.data(), payload.size())));
    TEST_ASSERT_EQUAL_UINT8(0, w.endTransmission());
    TEST_ASSERT_EQUAL_UINT8(45, mock.getReg8(CMD_VSELMIN));

    TEST_ASSERT_EQUAL_UINT8(0, w.requestFrom(AP33772S_ADDRESS, 0));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(TwoWire::kBufferSize),
                            w.requestFrom(AP33772S_ADDRESS, TwoWire::kBufferSize + 8));

    // probe() and scanBus() (found + empty)
    TEST_ASSERT_TRUE(w.probe(AP33772S_ADDRESS, 20));
    TEST_ASSERT_FALSE(w.probe(0x3C, 20));
    w.scanBus();
    mock.setFailProbe(true);
    w.scanBus();
    mock.setFailProbe(false);
}

static void test_wire_error_paths_and_uninit(void) {
    auto &mock = Ap33772sMock::instance();

    // Fresh uninitialized TwoWire: empty spans, new_bus failure
    TwoWire local;
    local.scanBus();
    TEST_ASSERT_FALSE(local.probe(AP33772S_ADDRESS, 10));
    TEST_ASSERT_FALSE(local.writeBytes(AP33772S_ADDRESS, {}));
    TEST_ASSERT_FALSE(local.writeRead(AP33772S_ADDRESS, {}, {}, false));

    mock.setFailNewBus(true);
    TEST_ASSERT_FALSE(local.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));
    mock.setFailNewBus(false);

    // add_device failure path on a fresh bus
    mock.setFailAddDev(true);
    TEST_ASSERT_TRUE(local.begin(ROTOPD_I2C_SDA_GPIO, ROTOPD_I2C_SCL_GPIO, ROTOPD_I2C_FREQ_HZ));
    std::array<uint8_t, 2> tx{CMD_TEMP, 0};
    std::array<uint8_t, 1> rx{0};
    TEST_ASSERT_FALSE(local.writeBytes(AP33772S_ADDRESS, tx));
    TEST_ASSERT_FALSE(local.writeRead(AP33772S_ADDRESS, std::span<const uint8_t>{tx.data(), 1}, rx, false));
    local.beginTransmission(AP33772S_ADDRESS);
    (void)local.write(CMD_TEMP);
    TEST_ASSERT_EQUAL_UINT8(2, local.endTransmission());
    TEST_ASSERT_EQUAL_UINT8(0, local.requestFrom(AP33772S_ADDRESS, 1));
    mock.setFailAddDev(false);

    // Transmit failure on initialized Wire
    mock.setFailNextTransmit(2);
    TEST_ASSERT_FALSE(mockWire().writeBytes(AP33772S_ADDRESS, tx));
}

static void test_ap33772s_apdo_refresh_and_api(void) {
    auto &mock = Ap33772sMock::instance();
    mock.loadStandardCharger();
    AP33772S pd(mockWire());

    pd.begin();
    pd.displayProfiles();
    pd.displayPDOInfo(0);  // invalid index
    pd.displayPDOInfo(1);  // fixed
    pd.displayPDOInfo(5);  // PPS
    pd.displayPDOInfo(8);  // AVS
    TEST_ASSERT_EQUAL_INT(5, pd.getPPSIndex());
    TEST_ASSERT_EQUAL_INT(8, pd.getAVSIndex());

    // Invalid voltage/current bounds
    TEST_ASSERT_FALSE(pd.setFixPDO(0, 3'000));
    TEST_ASSERT_FALSE(pd.setFixPDO(2, 6'000));
    TEST_ASSERT_FALSE(pd.setPPSPDO(5, 10'000, 6'000));
    TEST_ASSERT_FALSE(pd.setPPSPDO(5, 21'500, 3'000));
    TEST_ASSERT_FALSE(pd.setAVSPDO(8, 12'000, 5'000));
    TEST_ASSERT_FALSE(pd.setAVSPDO(8, 24'000, 6'000));

    // AVS keep-alive refresh & clear
    TEST_ASSERT_TRUE(pd.setAVSPDO(8, 24'000, 5'000));
    TEST_ASSERT_TRUE(pd.isAVSActive());
    TEST_ASSERT_TRUE(pd.refreshAVS());
    pd.clearActiveApdo();
    TEST_ASSERT_FALSE(pd.refreshAVS());

    // PPS keep-alive refresh & clear
    TEST_ASSERT_TRUE(pd.setPPSPDO(5, 21'000, 3'000));
    TEST_ASSERT_TRUE(pd.isPPSActive());
    TEST_ASSERT_TRUE(pd.refreshPPS());
    pd.clearActiveApdo();
    TEST_ASSERT_FALSE(pd.refreshPPS());

    // Reset, clearMask, clearConfig
    TEST_ASSERT_TRUE(pd.reset());
    TEST_ASSERT_EQUAL_HEX8(0x01, mock.getReg8(CMD_PD_CMDMSG));
    TEST_ASSERT_TRUE(pd.setMask(Ap33772Mask::Ocp));
    TEST_ASSERT_TRUE(pd.clearMask(Ap33772Mask::Ocp));
    TEST_ASSERT_TRUE(pd.setConfig(Ap33772Config::OcpEn));
    TEST_ASSERT_TRUE(pd.clearConfig(Ap33772Config::OcpEn));

    // Pre-enable I2C read failure refuses VOUT ON
    mock.setFailNextReceive(2);
    TEST_ASSERT_FALSE(pd.setOutput(1));
}

static void test_ap33772s_ntc_and_thresholds(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());

    TEST_ASSERT_TRUE(pd.setNTC(10'000, 4'160, 1'928, 973));
    const std::array<uint16_t, 4> expected_ntc{10'000, 4'160, 1'928, 973};
    for (size_t i = 0; i < expected_ntc.size(); ++i) {
        const std::array<uint8_t, 1> cmd{static_cast<uint8_t>(CMD_TR25 + i)};
        std::array<uint8_t, 2> rx{0, 0};
        TEST_ASSERT_TRUE(mockWire().writeRead(AP33772S_ADDRESS, cmd, rx, false));
        const uint16_t val = static_cast<uint16_t>(rx[0]) | (static_cast<uint16_t>(rx[1]) << 8);
        TEST_ASSERT_EQUAL_UINT16(expected_ntc[i], val);
    }

    TEST_ASSERT_TRUE(pd.setUVPTHR(75));
    TEST_ASSERT_EQUAL_INT(75, pd.tryReadUVPTHR().value_or(-1));
    TEST_ASSERT_TRUE(pd.setUVPTHR(70));
    TEST_ASSERT_EQUAL_INT(70, pd.tryReadUVPTHR().value_or(-1));
    TEST_ASSERT_FALSE(pd.setUVPTHR(50));
    mock.setReg8(CMD_UVPTHR, 9);
    TEST_ASSERT_FALSE(pd.tryReadUVPTHR().has_value());

    TEST_ASSERT_TRUE(pd.setOCPTHR(3'000));
    TEST_ASSERT_TRUE(pd.tryReadOCPTHR().has_value());
    TEST_ASSERT_TRUE(pd.setDRTHR(120));
    TEST_ASSERT_TRUE(pd.tryReadDRTHR().has_value());
}

static void test_negotiator_edge_cases(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());
    PowerNegotiator nego(pd);
    std::atomic<bool> avs{false}, ready{false}, fault{false};

    // Empty PDOs -> no candidate, negotiate returns false
    mock.clearPdos();
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());
    TEST_ASSERT_FALSE(nego.selectBestCandidate().has_value());
    TEST_ASSERT_FALSE(nego.negotiate(avs, ready, fault, false, true));

    // Isolated VOUT (VOLTAGE=160 mV) succeeds when vout_isolated=true & preserves NewPdo bit
    mock.setPdoRaw(5, makePdo(true, true, 8, 1, 210));
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());
    xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::NewPdo), eSetBits);
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1);
            mock.setVreqMv(21'000);
            mock.setIreqMa(3'000);
            mock.setVoltageMv(160);
            xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::Ready), eSetBits);
        }
    });
    TEST_ASSERT_TRUE(nego.negotiate(avs, ready, fault, true, true));
    uint32_t leftover = 0;
    xTaskNotifyWait(0, 0xFFFFFFFFu, &leftover, 0);
    TEST_ASSERT_BITS_HIGH(std::to_underlying(RotoEvent::NewPdo), leftover);

    // Polling mode (use_interrupts=false) + Fault mid-settling abort
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1);
            mock.setVreqMv(21'000);
            mock.setIreqMa(3'000);
            mock.setVoltageMv(21'040);
        }
    });
    TEST_ASSERT_TRUE(nego.negotiate(avs, ready, fault, false, false));

    // Transmit failure on first candidate triggers fallback/failure cleanly
    mock.setWriteCallback(nullptr);
    mock.setFailNextTransmit(2);
    TEST_ASSERT_FALSE(nego.negotiate(avs, ready, fault, false, true));

    // Fault notification mid-settling aborts immediately
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(0);
            xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::Fault), eSetBits);
        }
    });
    TEST_ASSERT_FALSE(nego.negotiate(avs, ready, fault, false, true));
    // Clear any leftover Fault bit for subsequent tests
    xTaskNotifyWait(0, 0xFFFFFFFFu, &leftover, 0);
}

static void test_controller_telemetry_and_runtime_ovp(void) {
    auto &mock = Ap33772sMock::instance();
    mock.loadStandardCharger();
    mock.setVoltageMv(24'000);
    mock.setVreqMv(24'000);
    mock.setCurrentMa(1'200);
    mock.setIreqMa(5'000);
    mock.setTempC(38);
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1);
            mock.setVreqMv(24'000);
            mock.setIreqMa(5'000);
            mock.setVoltageMv(24'000);
            mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ready));
        }
    });

    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 40;
    cfg.keepalive_ms = 30;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);

    std::atomic<int> cb_count{0};
    std::mutex cb_mtx;
    RotoPDTelemetry last_t{};
    ctrl.setTelemetryCallback([&](const RotoPDTelemetry &t) {
        {
            std::lock_guard<std::mutex> lock(cb_mtx);
            last_t = t;
        }
        cb_count.fetch_add(1);
    });

    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());
    for (int i = 0; i < 40 && cb_count.load() < 2; ++i) vTaskDelay(pdMS_TO_TICKS(20));
    TEST_ASSERT_GREATER_OR_EQUAL(1, cb_count.load());
    RotoPDTelemetry copied_t{};
    {
        std::lock_guard<std::mutex> lock(cb_mtx);
        copied_t = last_t;
    }
    TEST_ASSERT_EQUAL_UINT32(24'000, copied_t.voltage_mv);
    TEST_ASSERT_EQUAL_INT(38, copied_t.temperature_c);
    const RotoPDTelemetry snap = ctrl.getTelemetry();
    TEST_ASSERT_EQUAL_UINT32(24'000, snap.voltage_mv);
    TEST_ASSERT_EQUAL_INT(38, snap.temperature_c);
    TEST_ASSERT_TRUE(snap.output_enabled);
    TEST_ASSERT_TRUE(snap.avs_active);

    // Runtime ADC OVP trip (26V > 25.5V) isolates & latches fault on Core 1
    // Clear keep-alive write callback so it does not overwrite simulated 26V back to 24V
    mock.setWriteCallback(nullptr);
    mock.setVoltageMv(26'000);
    for (int i = 0; i < 40 && !ctrl.hasFault(); ++i) vTaskDelay(pdMS_TO_TICKS(20));
    TEST_ASSERT_TRUE(ctrl.hasFault());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    ctrl.stop();
}

static void test_controller_newpdo_upgrade_and_drop(void) {
    auto &mock = Ap33772sMock::instance();
    mock.setPdoRaw(1, makePdo(true, false, 8,  0, 50));   // 5V Fixed
    mock.setPdoRaw(4, makePdo(true, false, 15, 0, 200));  // 20V @ 5A Fixed
    mock.setVoltageMv(20'000);
    mock.setVreqMv(20'000);
    mock.setCurrentMa(500);
    mock.setIreqMa(5'000);
    mock.setTempC(34);

    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            const uint8_t pdo_idx = static_cast<uint8_t>((mock.lastReqMsg() >> 12) & 0x0Fu);
            const uint32_t v_mv = (pdo_idx == 8) ? 24'000u : 20'000u;
            mock.setMsgResult(1);
            mock.setVreqMv(v_mv);
            mock.setIreqMa(5'000);
            mock.setVoltageMv(v_mv);
            mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ready));
        }
    });

    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 50;
    cfg.epr_wave2_wait_ms = 0; // Test specifically exercises post-energization SPR -> EPR upgrade
    RotoPDController &ctrl = createTestController(mockWire(), cfg);

    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());
    for (int i = 0; i < 40 && !ctrl.isOutputEnabled(); ++i) vTaskDelay(pdMS_TO_TICKS(15));
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());

    // Wave 2 EPR arrives: add 24V EPR AVS & raise NEWPDO -> seamless upgrade
    mock.setPdoRaw(8, makePdo(true, true, 15, 1, 140));
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::NewPdo));
    for (int i = 0; i < 40 && !ctrl.isAVSActive(); ++i) vTaskDelay(pdMS_TO_TICKS(15));
    TEST_ASSERT_TRUE(ctrl.isAVSActive());
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());
    TEST_ASSERT_FALSE(ctrl.hasFault());

    // Source drops to 5V-only -> VOUT MUST isolate
    mock.clearPdos();
    mock.setPdoRaw(1, makePdo(true, false, 8, 0, 50));
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::NewPdo));
    for (int i = 0; i < 40 && ctrl.isOutputEnabled(); ++i) vTaskDelay(pdMS_TO_TICKS(15));
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    ctrl.stop();
}

static void test_controller_begin_failure_paths(void) {
    auto &mock = Ap33772sMock::instance();
    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;

    // Uninitialized TwoWire rejected
    {
        TwoWire uninit;
        RotoPDController ctrl(uninit, cfg);
        TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, ctrl.begin());
    }

    // Readback mismatches fail closed (including OVPTHR and OTPTHR calibration)
    const std::array<uint8_t, 7> bad_regs{
        CMD_SYSTEM, CMD_VSELMIN, CMD_PDCONFIG, CMD_OVPTHR, CMD_OTPTHR, CMD_CONFIG, CMD_MASK
    };
    for (const uint8_t reg : bad_regs) {
        mock.reset();
        mock.setIgnoreWriteReg(reg);
        RotoPDController ctrl(mockWire(), cfg);
        TEST_ASSERT_EQUAL(ESP_FAIL, ctrl.begin());
    }

    // GPIO ISR failures roll back cleanly via stop()
    mock.reset();
    mock.setFailGpioConfig(true);
    {
        RotoPDController ctrl(mockWire(), cfg);
        TEST_ASSERT_EQUAL(ESP_FAIL, ctrl.begin());
    }
    mock.reset();
    mock.setFailGpioInstallIsr(true);
    {
        RotoPDController ctrl(mockWire(), cfg);
        TEST_ASSERT_EQUAL(ESP_FAIL, ctrl.begin());
    }
    mock.reset();
    mock.setFailGpioIsrAdd(true);
    {
        RotoPDController ctrl(mockWire(), cfg);
        TEST_ASSERT_EQUAL(ESP_FAIL, ctrl.begin());
    }
}

static void test_controller_deferred_isolation_and_legacy_wait(void) {
    auto &mock = Ap33772sMock::instance();
    mock.setOpMode(std::to_underlying(Ap33772OpMode::LgcyMod)); // Legacy 5V source
    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 50;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);
    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());
    // waitForSourceCapabilities returns immediately on legacy source
    TEST_ASSERT_FALSE(ctrl.waitForSourceCapabilities(50));

    // Stuck PD_INT HIGH triggers backoff safely without deadlocking
    mock.setGpioLevel(1);
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Started));
    vTaskDelay(pdMS_TO_TICKS(20));
    mock.setGpioLevel(0);

    // Energize VOUT first so deferred isolation is verified against a real ON -> OFF transition
    mock.setVreqMv(24'000);
    mock.setVoltageMv(24'000);
    TEST_ASSERT_TRUE(ctrl.setOutput(true));
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());
    const uint32_t sys_writes_before = mock.systemWriteCount();

    // Fail I2C write-only transmit during OCP so CMD_STATUS succeeds but VOUT isolation is deferred to Core 1
    mock.setFailNextWrite(2);
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ocp));
    for (int i = 0; i < 40 && (!ctrl.hasFault() || ctrl.isOutputEnabled()); ++i) vTaskDelay(pdMS_TO_TICKS(15));
    TEST_ASSERT_TRUE(ctrl.hasFault());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
    TEST_ASSERT_GREATER_THAN_UINT32(sys_writes_before, mock.systemWriteCount());
    TEST_ASSERT_EQUAL_HEX8(0x11, mock.lastSystemWrite());

    ctrl.stop();
}

// =============================================================================
// 5. UART Protocol & Host Power-Off Latch Tests
// =============================================================================
static void feedFrame(UartProtocol::UartLineFramer &framer,
                      const std::string_view wire,
                      std::optional<UartProtocol::UartFrameResult> &out_res) {
    out_res.reset();
    for (const char ch : wire) {
        if (const auto r = framer.feedByte(static_cast<uint8_t>(ch)); r.has_value()) {
            out_res = r;
        }
    }
}

static void test_uart_protocol_reference_frames_and_crc(void) {
    using namespace UartProtocol;
    std::array<char, ROTOPD_UART_MAX_LINE_LEN> buf{};

    const auto checkFrame = [&](const std::string_view payload, const std::string_view expected) {
        const size_t n = formatFrame(payload, buf);
        TEST_ASSERT_EQUAL_UINT32(expected.size(), n);
        TEST_ASSERT_EQUAL_MEMORY(expected.data(), buf.data(), n);
    };

    checkFrame("TEL_REQ",                    "$TEL_REQ*30\n");
    checkFrame("TEL,330467,24160,70,1740,28","$TEL,330467,24160,70,1740,28*AB\n");
    checkFrame("PWR_OFF,30,CONFIRM",         "$PWR_OFF,30,CONFIRM*35\n");
    checkFrame("ACK,PWR_OFF,30",             "$ACK,PWR_OFF,30*E7\n");
    checkFrame("PWR_ABORT",                  "$PWR_ABORT*0B\n");
    checkFrame("ACK,PWR_ABORT",              "$ACK,PWR_ABORT*67\n");
    checkFrame("ERR,BAD_CRC",                "$ERR,BAD_CRC*7C\n");
    TEST_ASSERT_EQUAL_HEX8(0x00u, crc8Ccitt({}));

    // Verify dedicated formatters produce identical bytes
    size_t n = formatTelemetry(330467, 24160, 70, 1740, 28, buf);
    TEST_ASSERT_EQUAL_MEMORY("$TEL,330467,24160,70,1740,28*AB\n", buf.data(), n);

    n = formatAckPwrOff(30, buf);
    TEST_ASSERT_EQUAL_MEMORY("$ACK,PWR_OFF,30*E7\n", buf.data(), n);

    n = formatAckPwrAbort(buf);
    TEST_ASSERT_EQUAL_MEMORY("$ACK,PWR_ABORT*67\n", buf.data(), n);

    n = formatError(UartError::BadCrc, buf);
    TEST_ASSERT_EQUAL_MEMORY("$ERR,BAD_CRC*7C\n", buf.data(), n);
}

static void test_uart_protocol_framer_and_validation(void) {
    using namespace UartProtocol;
    UartLineFramer framer;
    std::optional<UartFrameResult> res;

    // Noise before '$' and truncated frame restart on second '$'
    feedFrame(framer, "boot garbage\r\n$PARTIAL$TEL_REQ*30\n", res);
    TEST_ASSERT_TRUE(res.has_value());
    TEST_ASSERT_TRUE(res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::TelReq, res->command->type);

    // CRLF-terminated frame accepted cleanly
    feedFrame(framer, "$TEL_REQ*30\r\n", res);
    TEST_ASSERT_TRUE(res.has_value());
    TEST_ASSERT_TRUE(res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::TelReq, res->command->type);

    // Embedded CR, double CR, or CR-only lines must be discarded cleanly
    feedFrame(framer, "$TEL_\rREQ*30\n$TEL_REQ*3\r0\n$TEL_REQ*30\r\r\n$TEL_REQ*30\r", res);
    TEST_ASSERT_FALSE(res.has_value());
    feedFrame(framer, "$TEL_REQ*30\n", res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::TelReq, res->command->type);

    // Missing '*XX' trailer -> discarded silently
    feedFrame(framer, "$TEL_REQ\n$TEL_REQ*3\n$TEL_REQ*3g\n", res);
    TEST_ASSERT_FALSE(res.has_value());

    // Valid framing with bad CRC -> BadCrc error
    feedFrame(framer, "$TEL_REQ*31\n", res);
    TEST_ASSERT_TRUE(res.has_value());
    TEST_ASSERT_TRUE(res->error.has_value());
    TEST_ASSERT_EQUAL(UartError::BadCrc, *res->error);

    // Valid PWR_OFF at bounds (10 and 300)
    std::array<char, ROTOPD_UART_MAX_LINE_LEN> frame{};
    size_t n = formatFrame("PWR_OFF,10,CONFIRM", frame);
    feedFrame(framer, std::string_view(frame.data(), n), res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::PwrOff, res->command->type);
    TEST_ASSERT_EQUAL_UINT32(10, res->command->delay_s);

    n = formatFrame("PWR_OFF,300,CONFIRM", frame);
    feedFrame(framer, std::string_view(frame.data(), n), res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL_UINT32(300, res->command->delay_s);

    // Invalid PWR_OFF args -> BadArg
    for (const std::string_view bad : {
             "PWR_OFF",
             "PWR_OFF,9,CONFIRM",
             "PWR_OFF,301,CONFIRM",
             "PWR_OFF,30",
             "PWR_OFF,30,NOPE",
             "PWR_OFF,-30,CONFIRM",
             "PWR_OFF,30.0,CONFIRM",
         }) {
        n = formatFrame(bad, frame);
        feedFrame(framer, std::string_view(frame.data(), n), res);
        TEST_ASSERT_TRUE(res.has_value() && res->error.has_value());
        TEST_ASSERT_EQUAL(UartError::BadArg, *res->error);
    }

    // Unknown command -> BadCmd
    n = formatFrame("UNKNOWN_CMD", frame);
    feedFrame(framer, std::string_view(frame.data(), n), res);
    TEST_ASSERT_TRUE(res.has_value() && res->error.has_value());
    TEST_ASSERT_EQUAL(UartError::BadCmd, *res->error);

    // PWR_ABORT
    feedFrame(framer, "$PWR_ABORT*0B\n", res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::PwrAbort, res->command->type);

    // PWR_STATUS request & response formatting round-trip
    n = formatFrame("PWR_STATUS", frame);
    feedFrame(framer, std::string_view(frame.data(), n), res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::PwrStatus, res->command->type);

    n = formatPwrStatus(PowerOffStatus::Idle, 0, frame);
    TEST_ASSERT_EQUAL_UINT32(formatFrame("PWR_STATUS,IDLE,0", std::span<char>(frame).subspan(64)), n);
    TEST_ASSERT_EQUAL_MEMORY(frame.data() + 64, frame.data(), n);

    n = formatPwrStatus(PowerOffStatus::Armed, 24500, frame);
    TEST_ASSERT_EQUAL_UINT32(formatFrame("PWR_STATUS,ARMED,24500", std::span<char>(frame).subspan(64)), n);
    TEST_ASSERT_EQUAL_MEMORY(frame.data() + 64, frame.data(), n);

    n = formatPwrStatus(PowerOffStatus::HoldingOff, 0, frame);
    TEST_ASSERT_EQUAL_UINT32(formatFrame("PWR_STATUS,HOLDING_OFF,0", std::span<char>(frame).subspan(64)), n);
    TEST_ASSERT_EQUAL_MEMORY(frame.data() + 64, frame.data(), n);

    n = formatPwrStatus(PowerOffStatus::Executed, 0, frame);
    TEST_ASSERT_EQUAL_UINT32(formatFrame("PWR_STATUS,EXECUTED,0", std::span<char>(frame).subspan(64)), n);
    TEST_ASSERT_EQUAL_MEMORY(frame.data() + 64, frame.data(), n);

    // PWR_CYCLE valid & bounds
    feedFrame(framer, "$PWR_CYCLE,30,5,CONFIRM*27\n", res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::PwrCycle, res->command->type);
    TEST_ASSERT_EQUAL_UINT32(30, res->command->delay_s);
    TEST_ASSERT_EQUAL_UINT32(5, res->command->off_s);

    n = formatAckPwrCycle(30, 5, frame);
    TEST_ASSERT_EQUAL_MEMORY("$ACK,PWR_CYCLE,30,5*55\n", frame.data(), n);

    for (const std::string_view bad : {
             "PWR_CYCLE",
             "PWR_CYCLE,30,CONFIRM",
             "PWR_CYCLE,9,5,CONFIRM",
             "PWR_CYCLE,301,5,CONFIRM",
             "PWR_CYCLE,30,0,CONFIRM",
             "PWR_CYCLE,30,301,CONFIRM",
             "PWR_CYCLE,30,5,NOPE",
             "PWR_CYCLE,30,5",
         }) {
        n = formatFrame(bad, frame);
        feedFrame(framer, std::string_view(frame.data(), n), res);
        TEST_ASSERT_TRUE(res.has_value() && res->error.has_value());
        TEST_ASSERT_EQUAL(UartError::BadArg, *res->error);
    }

    // Oversized line (> 128 bytes) dropped cleanly; next valid frame succeeds
    std::string huge = "$";
    huge.append(140, 'A');
    huge += "*00\n$TEL_REQ*30\n";
    feedFrame(framer, huge, res);
    TEST_ASSERT_TRUE(res.has_value() && res->command.has_value());
    TEST_ASSERT_EQUAL(UartCommandType::TelReq, res->command->type);
}

static void test_controller_power_off_latch_blocks_reenable(void) {
    auto &mock = Ap33772sMock::instance();
    mock.setPdoRaw(1, makePdo(true, false, 8, 0, 90));  // 9V Fixed
    mock.setPdoRaw(2, makePdo(true, false, 15, 0, 200)); // 20V @ 5A Fixed
    mock.setVreqMv(20'000);
    mock.setVoltageMv(20'000);
    mock.setIreqMa(5'000);
    mock.setWriteCallback([&mock](uint8_t reg, std::span<const uint8_t>) {
        if (reg == CMD_PD_REQMSG) {
            mock.setMsgResult(1); // Success
            mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ready));
        }
    });

    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 50;
    cfg.epr_wave2_wait_ms = 0; // SPR-only mock; skip Wave 2 wait for fast test startup
    RotoPDController &ctrl = createTestController(mockWire(), cfg);
    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());
    for (int i = 0; i < 40 && !ctrl.isOutputEnabled(); ++i) vTaskDelay(pdMS_TO_TICKS(10));
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());

    // Host requests latched power-off
    TEST_ASSERT_TRUE(ctrl.latchPowerOff());
    TEST_ASSERT_TRUE(ctrl.isPowerOffLatched());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
    TEST_ASSERT_EQUAL_HEX8(0x11, mock.lastSystemWrite());

    // Manual re-enable must be refused
    TEST_ASSERT_FALSE(ctrl.setOutput(true));
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    // A charger NEWPDO upgrade (e.g. 24V) must NOT re-energize VOUT
    mock.setPdoRaw(3, makePdo(true, false, 15, 0, 240));
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::NewPdo));
    vTaskDelay(pdMS_TO_TICKS(60));
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());
    TEST_ASSERT_EQUAL_HEX8(0x11, mock.lastSystemWrite());

    // PWR_CYCLE restore succeeds when no hardware fault is active and VBUS is in envelope
    mock.setVreqMv(20'000);
    mock.setVoltageMv(20'000);
    TEST_ASSERT_TRUE(ctrl.restorePower());
    TEST_ASSERT_FALSE(ctrl.isPowerOffLatched());
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());

    // After a hardware fault latches, restorePower() MUST refuse to re-energize
    TEST_ASSERT_TRUE(ctrl.latchPowerOff());
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ocp));
    for (int i = 0; i < 40 && !ctrl.hasFault(); ++i) vTaskDelay(pdMS_TO_TICKS(10));
    TEST_ASSERT_TRUE(ctrl.hasFault());
    TEST_ASSERT_FALSE(ctrl.restorePower());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    ctrl.stop();
}

static void test_controller_cold_boot_waits_for_epr_wave2(void) {
    auto &mock = Ap33772sMock::instance();
    mock.reset();
    // Cold boot: Wave 1 SPR PDOs (up to 21V SPR PPS) already loaded before ESP32 boots
    mock.setPdoRaw(1, makePdo(true, false, 8,  0, 50));   // 5V @ 3A Fixed
    mock.setPdoRaw(5, makePdo(true, false, 15, 0, 200)); // 20V @ 5A Fixed
    mock.setPdoRaw(6, makePdo(true, true,  15, 2, 210)); // 5-21V @ 5A SPR PPS

    std::atomic<uint32_t> req_count{0};
    std::atomic<uint8_t>  first_pdo_idx{0};
    mock.setWriteCallback([&](uint8_t reg, std::span<const uint8_t>) {
        if (reg != CMD_PD_REQMSG) {
            return;
        }
        const uint16_t req  = mock.lastReqMsg();
        const uint8_t idx   = static_cast<uint8_t>((req >> 12) & 0x0Fu);
        const uint8_t v_raw = static_cast<uint8_t>(req & 0xFFu);
        if (req_count.fetch_add(1) == 0) {
            first_pdo_idx.store(idx);
        }
        if (idx >= 8) {
            const uint32_t v_mv = static_cast<uint32_t>(v_raw) * 200u;
            mock.setMsgResult(1);
            mock.setVreqMv(v_mv);
            mock.setIreqMa(5'000);
            mock.setVoltageMv(v_mv);
            mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ready));
        } else {
            mock.setMsgResult(1);
            mock.setVreqMv(21'000);
            mock.setIreqMa(5'000);
            mock.setVoltageMv(21'000);
            mock.raiseInterrupt(std::to_underlying(Ap33772Mask::Ready));
        }
    });

    RotoPDConfig cfg{};
    cfg.safety_core_id    = tskNO_AFFINITY;
    cfg.app_core_id       = tskNO_AFFINITY;
    cfg.telemetry_ms      = 50;
    cfg.epr_wave2_wait_ms = 500;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);

    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());
    // Wait explicitly until the app task enters the Wave 2 wait window
    for (int i = 0; i < 40 && !ctrl.isWaitingForEprWave2(); ++i) vTaskDelay(pdMS_TO_TICKS(5));
    TEST_ASSERT_TRUE(ctrl.isWaitingForEprWave2());
    TEST_ASSERT_EQUAL_UINT32(0, req_count.load());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    // Wave 2 EPR arrives via NEWPDO -> wakes immediately and negotiates 24V EPR AVS directly
    mock.setPdoRaw(8, makePdo(true, true, 15, 1, 140)); // 15-28V @ 5A EPR AVS
    mock.raiseInterrupt(std::to_underlying(Ap33772Mask::NewPdo));
    for (int i = 0; i < 40 && !ctrl.isOutputEnabled(); ++i) vTaskDelay(pdMS_TO_TICKS(15));

    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());
    TEST_ASSERT_TRUE(ctrl.isAVSActive());
    TEST_ASSERT_EQUAL_UINT8(8, first_pdo_idx.load());
    TEST_ASSERT_FALSE(ctrl.hasFault());

    ctrl.stop();
}

static void test_status_led_policy_mapping(void) {
    // Healthy output ON -> Off
    {
        RotoPDTelemetry t{};
        t.output_enabled = true;
        t.fault_active = false;
        t.power_off_latched = false;
        TEST_ASSERT_EQUAL(static_cast<int>(StatusLedState::Off),
                          static_cast<int>(evaluateStatusLedState(t)));
    }

    // Intentional host PWR_OFF / PWR_CYCLE -> Off
    {
        RotoPDTelemetry t{};
        t.output_enabled = false;
        t.fault_active = false;
        t.power_off_latched = true;
        TEST_ASSERT_EQUAL(static_cast<int>(StatusLedState::Off),
                          static_cast<int>(evaluateStatusLedState(t)));
    }

    // No valid PD contract / < 9V lockout -> Lockout
    {
        RotoPDTelemetry t{};
        t.output_enabled = false;
        t.fault_active = false;
        t.power_off_latched = false;
        TEST_ASSERT_EQUAL(static_cast<int>(StatusLedState::Lockout),
                          static_cast<int>(evaluateStatusLedState(t)));
    }

    // Hardware fault takes precedence over output_enabled and power_off_latched
    {
        RotoPDTelemetry t{};
        t.output_enabled = false;
        t.fault_active = true;
        t.power_off_latched = true;
        TEST_ASSERT_EQUAL(static_cast<int>(StatusLedState::Fault),
                          static_cast<int>(evaluateStatusLedState(t)));
    }
    {
        RotoPDTelemetry t{};
        t.output_enabled = true;
        t.fault_active = true;
        t.power_off_latched = false;
        TEST_ASSERT_EQUAL(static_cast<int>(StatusLedState::Fault),
                          static_cast<int>(evaluateStatusLedState(t)));
    }
}

static void test_negotiator_config_clamping_and_newpdo_refresh(void) {
    auto &mock = Ap33772sMock::instance();
    AP33772S pd(mockWire());

    // Inverted bounds clamp consistently (min <= target <= max within [9V, 24V])
    NegotiationConfig inverted{};
    inverted.min_voltage_mv = 20'000;
    inverted.max_voltage_mv = 12'000;
    inverted.target_voltage_mv = 24'000;
    inverted.max_power_w = 100'000; // Large power ceiling must not truncate modulo 2^32
    PowerNegotiator nego(pd, inverted);
    TEST_ASSERT_EQUAL_UINT32(20'000, nego.getConfig().min_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(20'000, nego.getConfig().max_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(20'000, nego.getConfig().target_voltage_mv);
    TEST_ASSERT_EQUAL_UINT32(5'000, nego.calculateSafeCurrent(20'000, 5'000));

    // Mid-negotiation NEWPDO during rejected candidate refreshes PDO table instead of using stale indices
    nego.setConfig(NegotiationConfig{});
    mock.clearPdos();
    mock.setPdoRaw(2, makePdo(true, false, 8, 0, 150)); // 15V @ 3A Fixed
    mock.setPdoRaw(3, makePdo(true, false, 8, 0, 200)); // 20V @ 3A Fixed
    TEST_ASSERT_TRUE(pd.readSourceCapabilities());

    std::atomic<bool> avs{false}, ready{false}, fault{false};
    int req_num = 0;
    mock.setWriteCallback([&mock, &req_num](uint8_t reg, std::span<const uint8_t>) {
        if (reg != CMD_PD_REQMSG) return;
        ++req_num;
        if (req_num == 1) {
            // Reject stale PDO #3 and simulate charger re-advertising PDO #2 as 12V @ 3A
            mock.setMsgResult(2);
            mock.clearPdos();
            mock.setPdoRaw(2, makePdo(true, false, 8, 0, 120)); // 12V @ 3A Fixed
            xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::NewPdo), eSetBits);
        } else {
            mock.setMsgResult(1);
            mock.setVreqMv(12'000);
            mock.setIreqMa(3'000);
            mock.setVoltageMv(12'000);
            xTaskNotify(xTaskGetCurrentTaskHandle(), std::to_underlying(RotoEvent::Ready), eSetBits);
        }
    });

    TEST_ASSERT_TRUE(nego.negotiate(avs, ready, fault, false, true));
    TEST_ASSERT_EQUAL_INT(2, req_num);
    TEST_ASSERT_EQUAL_UINT32(12'000, nego.getActiveContract().voltage_mv);
}

static void test_controller_begin_guards_and_ramp_power_off(void) {
    auto &mock = Ap33772sMock::instance();

    // Invalid int_gpio rejected before creating tasks
    {
        RotoPDConfig bad_cfg{};
        bad_cfg.int_gpio = GPIO_NUM_NC;
        RotoPDController ctrl(mockWire(), bad_cfg);
        TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, ctrl.begin());
    }

    // Double begin() is idempotent and does not spawn duplicate tasks
    RotoPDConfig cfg{};
    cfg.safety_core_id = tskNO_AFFINITY;
    cfg.app_core_id = tskNO_AFFINITY;
    cfg.telemetry_ms = 200;
    cfg.epr_wave2_wait_ms = 0;
    RotoPDController &ctrl = createTestController(mockWire(), cfg);
    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());
    TEST_ASSERT_EQUAL(ESP_OK, ctrl.begin());

    // Host latchPowerOff() arriving during setOutput(true) ramp poll must NOT latch a permanent hardware fault
    mock.setVreqMv(24'000);
    mock.setVoltageMv(0); // Ramping from 0V while VOUT is being enabled
    struct LatchHelper {
        RotoPDController *ctrl;
        std::atomic<bool> done{false};
        static void run(void *arg) {
            auto *self = static_cast<LatchHelper *>(arg);
            vTaskDelay(pdMS_TO_TICKS(30));
            (void)self->ctrl->latchPowerOff();
            self->done.store(true, std::memory_order_release);
            vTaskDelete(nullptr);
        }
    } helper{ &ctrl };
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(LatchHelper::run, "latch_helper", 2'048, &helper, 5, nullptr));
    TEST_ASSERT_FALSE(ctrl.setOutput(true));
    for (int i = 0; i < 40 && !helper.done.load(std::memory_order_acquire); ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    TEST_ASSERT_TRUE(helper.done.load(std::memory_order_acquire));
    TEST_ASSERT_FALSE(ctrl.hasFault());
    TEST_ASSERT_TRUE(ctrl.isPowerOffLatched());
    TEST_ASSERT_FALSE(ctrl.isOutputEnabled());

    // Subsequent PWR_CYCLE restore succeeds because no hardware fault was latched
    mock.setVoltageMv(24'000);
    TEST_ASSERT_TRUE(ctrl.restorePower());
    TEST_ASSERT_TRUE(ctrl.isOutputEnabled());

    ctrl.stop();
}

extern "C" void app_main(void) {
    UNITY_BEGIN();

    RUN_TEST(test_ap33772s_pdo_parsing_detect_and_vmin);
    RUN_TEST(test_ap33772s_voltage_envelope_and_5a_clamp);
    RUN_TEST(test_ap33772s_adc_and_status_clear_on_read);

    RUN_TEST(test_wire_transient_failure_recovers_bus);
    RUN_TEST(test_wire_no_retry_resets_bus_without_retrying);

    RUN_TEST(test_negotiator_candidate_ranking_and_tiebreak);
    RUN_TEST(test_negotiator_9v_margin_and_uvp_rejection);
    RUN_TEST(test_negotiator_fallback_when_top_candidate_rejected);
    RUN_TEST(test_negotiator_power_limit_derating);

    RUN_TEST(test_controller_boot_lockout_isr_and_fault_isolation);
    RUN_TEST(test_controller_pre_energization_dual_gate);
    RUN_TEST(test_controller_ovp_and_otp_fault_latch);
    RUN_TEST(test_controller_uvp_only_trips_when_vout_on);

    RUN_TEST(test_wire_arduino_api_probe_and_scan);
    RUN_TEST(test_wire_error_paths_and_uninit);
    RUN_TEST(test_ap33772s_apdo_refresh_and_api);
    RUN_TEST(test_ap33772s_ntc_and_thresholds);
    RUN_TEST(test_negotiator_edge_cases);
    RUN_TEST(test_controller_telemetry_and_runtime_ovp);
    RUN_TEST(test_controller_newpdo_upgrade_and_drop);
    RUN_TEST(test_controller_begin_failure_paths);
    RUN_TEST(test_controller_deferred_isolation_and_legacy_wait);

    RUN_TEST(test_uart_protocol_reference_frames_and_crc);
    RUN_TEST(test_uart_protocol_framer_and_validation);
    RUN_TEST(test_controller_power_off_latch_blocks_reenable);
    RUN_TEST(test_controller_cold_boot_waits_for_epr_wave2);
    RUN_TEST(test_status_led_policy_mapping);
    RUN_TEST(test_negotiator_config_clamping_and_newpdo_refresh);
    RUN_TEST(test_controller_begin_guards_and_ramp_power_off);

    const int failures = UNITY_END();
    exit(failures == 0 ? 0 : 1);
}
