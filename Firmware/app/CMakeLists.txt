cmake_minimum_required(VERSION 3.22)

enable_language(C CXX ASM)

add_library(app STATIC
    src/app.cpp
)

target_include_directories(app PUBLIC
    include
)

target_compile_features(app PUBLIC cxx_std_17)

target_link_libraries(app PRIVATE stm32cubemx)
target_link_libraries(app PRIVATE ThreadX)
target_link_libraries(app PRIVATE NetXDuo)