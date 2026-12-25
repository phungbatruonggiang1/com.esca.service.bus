cmake_minimum_required(VERSION 3.16)
project(esca-bus VERSION 0.1.0 LANGUAGES CXX)

# The M6 services of the ESCA platform (SDD-61, SDD-62):
#   esca-busd      CAN, serial/Modbus, I2C, SPI, GPIO/DIO   vn.sparc.esca.Bus1
#   esca-vehicled  DBC-decoded vehicle signals              vn.sparc.esca.Vehicle1

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(GNUInstallDirs)
find_package(PkgConfig REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(ESCACORE REQUIRED IMPORTED_TARGET esca-core)

add_compile_options(-Wall -Wextra)

add_library(bus-logic STATIC
    src/bus/modbus.cpp src/bus/devices.cpp src/bus/access.cpp
    src/vehicle/dbc.cpp src/vehicle/signals.cpp)
target_include_directories(bus-logic PUBLIC src/bus src/vehicle include)
target_link_libraries(bus-logic PUBLIC nlohmann_json::nlohmann_json)

add_executable(esca-busd src/bus/main.cpp)
target_link_libraries(esca-busd PRIVATE bus-logic PkgConfig::ESCACORE Threads::Threads)
add_executable(esca-vehicled src/vehicle/main.cpp)
target_link_libraries(esca-vehicled PRIVATE bus-logic PkgConfig::ESCACORE)
install(TARGETS esca-busd esca-vehicled RUNTIME DESTINATION ${CMAKE_INSTALL_SBINDIR})
install(DIRECTORY include/esca DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
configure_file(data/pkgconfig/esca-bus-client.pc.in esca-bus-client.pc @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/esca-bus-client.pc DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)

# The client header must compile on its own.
add_library(bus-client-check OBJECT test/client_check.cpp)
target_include_directories(bus-client-check PRIVATE include)
target_link_libraries(bus-client-check PRIVATE PkgConfig::ESCACORE)

install(DIRECTORY data/systemd/ DESTINATION ${CMAKE_INSTALL_LIBDIR}/systemd/system)
install(DIRECTORY data/dbus/ DESTINATION ${CMAKE_INSTALL_DATADIR}/dbus-1/system.d)
install(DIRECTORY data/defaults/ DESTINATION ${CMAKE_INSTALL_DATADIR}/esca)

option(ESCA_BUS_TESTS "Build the tests" ON)
if(ESCA_BUS_TESTS)
    add_executable(bus-test test/bus_test.cpp)
    target_link_libraries(bus-test PRIVATE bus-logic Threads::Threads)
    enable_testing()
    add_test(NAME bus-test COMMAND bus-test)
endif()

install(FILES data/udev/60-esca-bus.rules DESTINATION ${CMAKE_INSTALL_LIBDIR}/udev/rules.d)
