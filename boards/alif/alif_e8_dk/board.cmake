# SPDX-License-Identifier: Apache-2.0

if(CONFIG_SOC_AE822FA0E5597XX0_RTSS_HP)
board_runner_args(alif_flash "--device=AE822FA0E5597_HP")
elseif(CONFIG_SOC_AE822FA0E5597XX0_RTSS_HE)
board_runner_args(alif_flash "--device=AE822FA0E5597_HE")
elseif(CONFIG_SOC_AE402FA0E5597XX0_RTSS_HP)
board_runner_args(alif_flash "--device=AE402FA0E5597_HP")
elseif(CONFIG_SOC_AE402FA0E5597XX0_RTSS_HE)
board_runner_args(alif_flash "--device=AE402FA0E5597_HE")
elseif(CONFIG_SOC_AE822FA0E5597XX0_APSS)
board_runner_args(alif_flash "--device=AE822FA0E5597_A32")
endif()

# The non-secure variants are programmed with the Alif Security Toolkit,
# together with the BL2 and TF-M images, see the board documentation.
if(NOT CONFIG_TRUSTED_EXECUTION_NONSECURE)
  include(${ZEPHYR_BASE}/boards/common/alif_flash.board.cmake)
endif()

