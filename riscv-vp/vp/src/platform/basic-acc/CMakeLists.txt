# HW4 platform: upstream riscv-vp "basic" platform + MMFilter.
# Linked into an upstream riscv-vp checkout as vp/src/platform/basic-acc by
# HW4/setup.sh; reuses the upstream basic platform's peripherals (platform-basic).
add_executable(riscv-vp-acc main.cpp)
target_include_directories(riscv-vp-acc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(riscv-vp-acc rv32 platform-basic platform-common gdb-mc ${Boost_LIBRARIES} systemc pthread)
install(TARGETS riscv-vp-acc RUNTIME DESTINATION bin)
