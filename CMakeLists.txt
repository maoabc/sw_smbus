cmake_minimum_required(VERSION 3.22)
project(sw_smbus)





set(SW_SMBUS_SRC smbus.c)
set(INCLUDE_DIRS .)

add_library(sw_smbus STATIC
        ${SW_SMBUS_SRC}
        )

target_include_directories(sw_smbus PUBLIC ${INCLUDE_DIRS})
target_link_libraries(sw_smbus)


