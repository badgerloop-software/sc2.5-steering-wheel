cmake_minimum_required(VERSION 3.28.0)

# embedded-pio/adc and embedded-pio/dac are left out: they wrap the STM32 HAL
# and the steering wheel is an ESP32.
list(
    APPEND 
    EXTRA_CONF_FILE
        ${CMAKE_CURRENT_SOURCE_DIR}/embedded-pio/zephyrcan/zephyrcan.conf
        ${CMAKE_CURRENT_SOURCE_DIR}/embedded-pio/updatemanager_can/updatemanager_can.conf
        ${CMAKE_CURRENT_SOURCE_DIR}/embedded-pio/coordinator/coordinator.conf
        ${CMAKE_CURRENT_SOURCE_DIR}/embedded-pio/EEPROM/EEPROM.conf
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(steering_wheel)

add_subdirectory(embedded-pio/coordinator)
add_subdirectory(embedded-pio/zephyrcan)
add_subdirectory(embedded-pio/updatemanager_can)
add_subdirectory(embedded-pio/EEPROM)

target_include_directories(app 
    PRIVATE 
        inc
)

target_sources(app 
    PRIVATE 
        src/main.cpp
        src/IOManagement.cpp
        src/canSteering.cpp
        src/display.cpp
        src/tft.cpp
        src/odometer.cpp
)

target_link_libraries(app
    PRIVATE
        coordinator
        zephyrcan
        updatemanager_can
        EEPROM
)
