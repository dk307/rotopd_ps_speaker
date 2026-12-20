# SPDX-FileCopyrightText: 2022-2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: CC0-1.0
import os

import pytest
from pytest_embedded_idf.dut import IdfDut
from pytest_embedded_idf.utils import idf_parametrize

REPO_ROOT = os.path.dirname(os.path.abspath(__file__))
TARGET_TEST_APP = os.path.join(REPO_ROOT, 'components', 'rotopd', 'test_apps', 'target_test')


@pytest.mark.esp32s3
@idf_parametrize('target', ['esp32s3'], indirect=['target'])
def test_rotopd_boot_and_safety_lockout(dut: IdfDut) -> None:
    dut.expect_exact('CentyLab RotoPD 150W USB-PD 3.1 Controller')
    dut.expect_exact('Wi-Fi and Bluetooth hardware clocks gated, reset asserted & power domain isolated.')
    dut.expect_exact('I2C Master initialized:')
    dut.expect_exact('Silicon Locked: VOUT=OFF, VSELMIN=9000 mV')


@pytest.mark.esp32s3
@pytest.mark.parametrize('app_path', [TARGET_TEST_APP], indirect=True)
@idf_parametrize('target', ['esp32s3'], indirect=['target'])
def test_rotopd_unit_cases(dut: IdfDut) -> None:
    dut.run_all_single_board_cases(group='rotopd')
