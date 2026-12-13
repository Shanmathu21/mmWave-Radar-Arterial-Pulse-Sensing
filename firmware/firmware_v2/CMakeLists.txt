cmake_minimum_required(VERSION 3.20)
project(fyp_fw_v2 C ASM)

# ST HAL / CMSIS / USB device library (+ Bosch BMI270 API for the regenerated config blob) are not stored in this
# repository. Point FYP_THIRD_PARTY at a folder holding these clones (commits used and tested):
#   cmsis-core 01d1814, cmsis-device-h7 277b283, stm32h7xx-hal-driver 65e5c7e, stm32-mw-usb-device 6ca0212
#   (github.com/STMicroelectronics/<name>), bmi270-api 41129fc (github.com/boschsensortec/BMI270_SensorAPI)
set(FYP_THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/third_party" CACHE PATH "folder with the ST/Bosch library clones")
if(NOT EXISTS "${FYP_THIRD_PARTY}/stm32h7xx-hal-driver/Inc/stm32h7xx_hal.h")
    message(FATAL_ERROR "ST libraries not found in FYP_THIRD_PARTY=${FYP_THIRD_PARTY} - configure with "
                        "-DFYP_THIRD_PARTY=<path to third_party> (see README.md)")
endif()
set(TP ${FYP_THIRD_PARTY})
set(HAL ${TP}/stm32h7xx-hal-driver)
set(USBLIB ${TP}/stm32-mw-usb-device)
set(LD ${CMAKE_CURRENT_SOURCE_DIR}/STM32H743VITx_FLASH.ld)

add_executable(fw_v2.elf
    src/main.c
    src/clock.c
    src/timebase.c
    src/transport.c
    src/stm32h7xx_it.c
    src/bgt60.c
    src/log.c
    src/bgt60_cfg.c
    src/radar.c
    src/ppg.c
    src/max86174_port.c
    lib/max86174-stm32/Src/max86174.c
    src/cmd.c
    src/imu.c
    src/bmi270_config.c
    src/w25n.c
    src/flashlog.c
    src/app.c
    src/tap.c
    src/vmon.c
    usb/usbd_conf.c
    usb/usbd_desc.c
    usb/usbd_cdc_if.c
    ${TP}/cmsis-device-h7/Source/Templates/system_stm32h7xx.c
    ${TP}/cmsis-device-h7/Source/Templates/gcc/startup_stm32h743xx.s
    ${HAL}/Src/stm32h7xx_hal.c
    ${HAL}/Src/stm32h7xx_hal_cortex.c
    ${HAL}/Src/stm32h7xx_hal_rcc.c
    ${HAL}/Src/stm32h7xx_hal_rcc_ex.c
    ${HAL}/Src/stm32h7xx_hal_pwr.c
    ${HAL}/Src/stm32h7xx_hal_pwr_ex.c
    ${HAL}/Src/stm32h7xx_hal_gpio.c
    ${HAL}/Src/stm32h7xx_hal_spi.c
    ${HAL}/Src/stm32h7xx_hal_i2c.c
    ${HAL}/Src/stm32h7xx_hal_i2c_ex.c
    ${HAL}/Src/stm32h7xx_hal_spi_ex.c
    ${HAL}/Src/stm32h7xx_hal_dma.c
    ${HAL}/Src/stm32h7xx_hal_dma_ex.c
    ${HAL}/Src/stm32h7xx_hal_mdma.c
    ${HAL}/Src/stm32h7xx_hal_adc.c
    ${HAL}/Src/stm32h7xx_hal_adc_ex.c
    ${HAL}/Src/stm32h7xx_hal_pcd.c
    ${HAL}/Src/stm32h7xx_hal_pcd_ex.c
    ${HAL}/Src/stm32h7xx_ll_usb.c
    ${USBLIB}/Core/Src/usbd_core.c
    ${USBLIB}/Core/Src/usbd_ctlreq.c
    ${USBLIB}/Core/Src/usbd_ioreq.c
    ${USBLIB}/Class/CDC/Src/usbd_cdc.c
)
target_include_directories(fw_v2.elf PRIVATE
    src usb
    lib/max86174-stm32/Inc
    ${TP}/cmsis-core/CMSIS/Core/Include
    ${TP}/cmsis-device-h7/Include
    ${HAL}/Inc
    ${USBLIB}/Core/Inc
    ${USBLIB}/Class/CDC/Inc
)
# STM32H743VIT6 has no SMPS; board uses the internal LDO with VCAP caps C35/C36 (MCU.SchDoc).
# Same as the reset default (PWR_CR3 LDOEN=1 read from the chip), so no supply change.
target_compile_definitions(fw_v2.elf PRIVATE STM32H743xx USE_HAL_DRIVER USE_PWR_LDO_SUPPLY)
# 19-FYP-2023 max86174-stm32 library (lib/max86174-stm32/FYP_CHANGES.md): our I2C transport replaces its SPI one
target_compile_definitions(fw_v2.elf PRIVATE MAX86174_EXTERNAL_TRANSPORT "MAX86174_HAL_HEADER=\"stm32h7xx_hal.h\"")
target_compile_options(fw_v2.elf PRIVATE -O2 -g3 -std=gnu11 -Wno-unused-parameter)
option(FYP_DIAG_NO_PLL "Diagnostic: stay on HSI 64 MHz, no PLL / VOS change" OFF)
if(FYP_DIAG_NO_PLL)
    target_compile_definitions(fw_v2.elf PRIVATE FYP_DIAG_NO_PLL)
endif()
target_link_options(fw_v2.elf PRIVATE -T${LD} -Wl,-Map=fw_v2.map,--print-memory-usage)

add_custom_command(TARGET fw_v2.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary fw_v2.elf fw_v2.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex fw_v2.elf fw_v2.hex
    COMMAND ${CMAKE_SIZE} fw_v2.elf)
