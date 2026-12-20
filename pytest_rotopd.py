# SPDX-FileCopyrightText: 2022-2025 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: CC0-1.0
import pytest
from pytest_embedded_idf.dut import IdfDut
from pytest_embedded_idf.utils import idf_parametrize


@pytest.mark.esp32s3
@idf_parametrize('target', ['esp32s3'], indirect=['target'])
def test_rotopd_boot_and_safety_lockout(dut: IdfDut) -> None:
    dut.expect_exact('CentyLab RotoPD 150W USB-PD 3.1 Controller')
    dut.expect_exact('Wi-Fi and Bluetooth hardware clocks gated, reset asserted & power domain isolated.')
    dut.expect_exact('I2C Master initialized:')
    dut.expect_exact('Silicon Locked: VOUT=OFF, VSELMIN=9000 mV')
