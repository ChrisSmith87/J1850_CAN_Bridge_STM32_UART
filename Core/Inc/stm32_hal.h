/**
 * @file stm32_hal.h
 * @brief Selects the HAL for the MCU being built.
 *
 * STM32G030xx is defined by cmake/stm32g0/CMakeLists.txt (G0-* presets).
 * STM32C031xx is defined by cmake/stm32cubemx/CMakeLists.txt.
 */
#ifndef STM32_HAL_H
#define STM32_HAL_H

#if defined(STM32G030xx)
#include "stm32g0xx_hal.h"
#else
#include "stm32c0xx_hal.h"
#endif

#endif /* STM32_HAL_H */
