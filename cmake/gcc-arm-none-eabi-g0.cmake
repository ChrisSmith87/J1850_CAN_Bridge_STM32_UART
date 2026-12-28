# Same toolchain as the C0 build, with the G0 linker script (64K flash, 8K RAM).
include(${CMAKE_CURRENT_LIST_DIR}/gcc-arm-none-eabi.cmake)
string(REPLACE "STM32C031K6UX_FLASH.ld" "STM32G030X8_FLASH.ld"
       CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
if(NOT CMAKE_EXE_LINKER_FLAGS MATCHES "STM32G030X8_FLASH.ld")
    message(FATAL_ERROR "G0 linker script was not applied; check gcc-arm-none-eabi.cmake")
endif()
set(TARGET_STM32G0 ON)
