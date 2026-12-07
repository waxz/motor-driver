# dm_u2can - Damiao USB-to-CAN example + demo of the helpers in ./cmake
#
# Quick start (CMake >= 3.25, see CMakePresets.json):
#   cmake --workflow --preset linux-debug      # Ubuntu: configure + build + test (ASan/UBSan on)
#   cmake --workflow --preset linux-release    # Ubuntu: ... + package (.tar.gz)
#   cmake --workflow --preset windows-msvc     # Windows, Visual Studio: ... + package (.zip)
#   cmake --workflow --preset windows-mingw    # Windows, MinGW (g++/ninja on PATH, e.g. CLion's)
#
# Manual steps (any CMake >= 3.16):
#   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release [-DDM_DEMO_SUPERBUILD=ON]
#   cmake --build build --config Release --parallel
#   ctest --test-dir build -C Release --output-on-failure
#   cmake --install build --config Release --prefix out/install
#   cd build && cpack -C Release
#
# Options: DM_BUILD_DEMO, DM_DEMO_SUPERBUILD, DM_PRINT_TARGET_INFO (below) and
#          DM_ENABLE_SANITIZERS, DM_ENABLE_NATIVE_ARCH, DM_ENABLE_FAST_MATH, DM_ENABLE_HARDENING (cmake/common.cmake)

cmake_minimum_required(VERSION 3.16...4.1)

project(dm_u2can VERSION 1.0.0 LANGUAGES CXX)


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON) # static libs linked into shared libs need -fPIC


# ---------------------------------------------------------------------------------------------------------
# Step 1: load the helper modules (order matters: common sets output dirs used by the others)
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(common)
include(super_build)
include(GenerateExportHeader)


option(DM_BUILD_DEMO "Build the portable demo (dm_codec library + dm_demo executable)" ON)
option(DM_DEMO_SUPERBUILD "Download and build {fmt} at configure time for dm_demo" OFF)
option(DM_PRINT_TARGET_INFO "Print include dirs / properties of the demo targets" OFF)

enable_testing()

#https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
build_external_project(nlohmann_json
        URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
        SOURCE_ONLY)
add_library(nlohmann_json INTERFACE)
target_include_directories(nlohmann_json INTERFACE  ${nlohmann_json_ROOT}/single_include )


#https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz
build_external_project(Eigen3
        URL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz
        SOURCE_ONLY)
add_library(Eigen3 INTERFACE)
target_include_directories(Eigen3 INTERFACE  ${Eigen3_ROOT} )


# ---------------------------------------------------------------------------------------------------------
# Step 2: the motor example. The driver uses the Linux serial API (termios, linux/serial.h).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(test_damiao src/test_damiao.cpp)
    target_include_directories(test_damiao PRIVATE include src)
#    link_threads(test_damiao)
    set_common_flags(test_damiao) # warnings + hardening + release optimization
    set_asan(test_damiao)         # ASan/UBSan when DM_ENABLE_SANITIZERS=ON
#    install_target(test_damiao)


    add_library(motorlab_core STATIC src/core/types.cpp src/core/actuator.cpp src/core/safety.cpp src/core/lifecycle.cpp)
    target_include_directories(motorlab_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(motorlab_core PUBLIC nlohmann_json)
    target_compile_features(motorlab_core PUBLIC cxx_std_17)

    add_library(motorlab_algorithms STATIC src/algorithms/estimation.cpp src/algorithms/online_identification.cpp src/algorithms/trajectory.cpp)
    target_link_libraries(motorlab_algorithms PUBLIC motorlab_core
            Eigen3
    )
    target_compile_options(motorlab_algorithms PRIVATE ${MOTORLAB_OPTIMIZE})

    add_library(motorlab_damiao_protocol STATIC src/drivers/damiao/damiao_protocol.cpp)
    target_link_libraries(motorlab_damiao_protocol PUBLIC motorlab_core)

    option(MOTORLAB_DAMIAO_HARDWARE "Build the production Damiao driver (DM SDK, Linux)" ON)
    add_library(motorlab_damiao_driver STATIC src/drivers/damiao/damiao_driver.cpp)

    target_include_directories(motorlab_damiao_driver PRIVATE ./include)
    target_link_libraries(motorlab_damiao_driver PUBLIC motorlab_damiao_protocol)

    # Example: every motor of a config file, from connecting to feedback (examples/arm6_demo.py in Python)
    add_executable(arm6_demo examples/arm6_demo.cpp)
    target_include_directories(arm6_demo PRIVATE src)
    target_link_libraries(arm6_demo PRIVATE motorlab_damiao_driver motorlab_algorithms)
    set_common_flags(arm6_demo)

    # Python bindings (pybind11): the package `motorlab` in <build>/python. Picks the active venv's
    # Python ($VIRTUAL_ENV), or -DPython_EXECUTABLE=...; needs its headers (Development.Module).
    option(MOTORLAB_PYTHON "Build the Python bindings (pybind11)" ON)
    if(MOTORLAB_PYTHON)
        find_package(Python 3.8 COMPONENTS Interpreter Development.Module)
        if(NOT Python_FOUND)
            message(WARNING "Python bindings skipped: no Python with headers found "
                    "(activate a venv or pass -DPython_EXECUTABLE=...; or -DMOTORLAB_PYTHON=OFF)")
        else()
            build_external_project(pybind11
                    URL https://github.com/pybind/pybind11/archive/refs/tags/v3.0.1.tar.gz
                    SOURCE_ONLY)
            set(PYBIND11_FINDPYTHON ON)
            add_subdirectory(${pybind11_SOURCE_DIR} ${CMAKE_BINARY_DIR}/_deps/pybind11 EXCLUDE_FROM_ALL)

            pybind11_add_module(motorlab_python python/src/motorlab_py.cpp)
            target_link_libraries(motorlab_python PRIVATE motorlab_damiao_driver motorlab_algorithms nlohmann_json)
            set(motorlab_python_dir ${CMAKE_BINARY_DIR}/python/motorlab)
            set_target_properties(motorlab_python PROPERTIES OUTPUT_NAME _motorlab
                    LIBRARY_OUTPUT_DIRECTORY ${motorlab_python_dir})
            add_custom_command(TARGET motorlab_python POST_BUILD
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    ${CMAKE_CURRENT_SOURCE_DIR}/python/motorlab/__init__.py ${motorlab_python_dir}/__init__.py)

            add_test(NAME python_bindings
                    COMMAND ${Python_EXECUTABLE} -m unittest discover -v -s ${CMAKE_CURRENT_SOURCE_DIR}/python/tests)
            set_tests_properties(python_bindings PROPERTIES ENVIRONMENT "PYTHONPATH=${CMAKE_BINARY_DIR}/python")

            install(TARGETS motorlab_python LIBRARY DESTINATION python/motorlab)
            install(FILES python/motorlab/__init__.py DESTINATION python/motorlab)
            message(STATUS "Python bindings: ${Python_EXECUTABLE} (${Python_VERSION}) -> ${CMAKE_BINARY_DIR}/python")
        endif()
    endif()



else()
    message(FATAL_ERROR "test_damiao skipped: the Damiao driver only supports Linux (termios serial API)")

endif()



# Install: the SDK (libraries + headers), and the app with every DLL / .so it needs
install(TARGETS  test_damiao)
#install(DIRECTORY include/ ${CMAKE_CURRENT_BINARY_DIR}/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install_deps(test_damiao)

# Packages (zip / NSIS installer on Windows, tar.gz / deb on Linux): build.cmake --package
set(CPACK_PACKAGE_CONTACT "Demo Maintainer <demo@example.com>")
include(package)


# ---------------------------------------------------------------------------------------------------------
message(STATUS "")
message(STATUS "dm_u2can configuration")
message(STATUS "  Compiler      : ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION} (${CMAKE_SYSTEM_NAME}/${CMAKE_SYSTEM_PROCESSOR})")
message(STATUS "  Generator     : ${CMAKE_GENERATOR}")
message(STATUS "  Build type    : ${CMAKE_BUILD_TYPE}")
message(STATUS "  Sanitizers    : ${DM_ENABLE_SANITIZERS} (Debug builds only)")
message(STATUS "  Hardening     : ${DM_ENABLE_HARDENING}")
message(STATUS "  Native arch   : ${DM_ENABLE_NATIVE_ARCH}   fast-math: ${DM_ENABLE_FAST_MATH}")
message(STATUS "  Demo / fmt    : ${DM_BUILD_DEMO} / ${DM_DEMO_SUPERBUILD}")
message(STATUS "  Install prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "")
