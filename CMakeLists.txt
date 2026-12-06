## @file   CMakeLists.txt
#
#  @brief  Motor control library, host simulation and unit tests
#
#  @date   2025-02-07
#  @author Aryan Kashem
#
#  @details As the top level project this builds everything. Pulled in with add_subdirectory() it only
#           defines the mc::core library, and the parent links it plus its own HAL implementation

cmake_minimum_required(VERSION 3.16)
project(MotorControl VERSION 0.1.0 LANGUAGES C)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  set(MC_IS_TOP_LEVEL ON)
else()
  set(MC_IS_TOP_LEVEL OFF)
endif()

option(MC_BUILD_TESTS "Build the Unity unit tests" ${MC_IS_TOP_LEVEL})
option(MC_BUILD_SIM "Build the host simulation executable" ${MC_IS_TOP_LEVEL})
option(MC_BUILD_PYTHON_LIBS "Build shared libraries for the Python visualizers" ${MC_IS_TOP_LEVEL})
option(MC_SANITIZE "Build the library and tests with AddressSanitizer and UBSan (GCC or Clang host builds)" OFF)
option(MC_WERROR "Treat warnings as errors in the library and tests" OFF)

set(MC_WARNING_FLAGS -Wall -Wextra -Wdouble-promotion)
if(MC_WERROR)
  list(APPEND MC_WARNING_FLAGS -Werror)
endif()

set(MC_SANITIZE_FLAGS -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)

#-----------------------------------------------------------------------------------------------------------------------
# Core library, hardware agnostic. Calls the hal_* API, which the final executable provides
#-----------------------------------------------------------------------------------------------------------------------

set(MC_UTILS_SOURCES
  ${PROJECT_SOURCE_DIR}/utils/src/math_utils.c
  ${PROJECT_SOURCE_DIR}/utils/src/pid.c
  ${PROJECT_SOURCE_DIR}/utils/src/pll.c
  ${PROJECT_SOURCE_DIR}/utils/src/svpwm.c
  ${PROJECT_SOURCE_DIR}/utils/src/transform_utils.c
)

set(MC_CORE_SOURCES
  ${MC_UTILS_SOURCES}
  ${PROJECT_SOURCE_DIR}/core/src/motor.c
  ${PROJECT_SOURCE_DIR}/core/bldc_6step/src/bldc_6step_common.c
  ${PROJECT_SOURCE_DIR}/core/bldc_6step/src/bldc_6step_sensored.c
  ${PROJECT_SOURCE_DIR}/core/bldc_6step/src/bldc_6step_sensorless.c
  ${PROJECT_SOURCE_DIR}/core/foc_pmsm/src/foc_field_weakening.c
  ${PROJECT_SOURCE_DIR}/core/foc_pmsm/src/foc_sensored.c
  ${PROJECT_SOURCE_DIR}/core/foc_pmsm/src/observers/backemf_pll_observer.c
)

add_library(motor_core STATIC ${MC_CORE_SOURCES})
add_library(mc::core ALIAS motor_core)

target_include_directories(motor_core PUBLIC
  ${PROJECT_SOURCE_DIR}/core/inc
  ${PROJECT_SOURCE_DIR}/core/bldc_6step/inc
  ${PROJECT_SOURCE_DIR}/core/foc_pmsm/inc
  ${PROJECT_SOURCE_DIR}/utils/inc
  ${PROJECT_SOURCE_DIR}/hal/inc
)

target_compile_features(motor_core PUBLIC c_std_11)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  # -Wdouble-promotion catches accidental double math, which is software emulated on a single precision FPU
  target_compile_options(motor_core PRIVATE ${MC_WARNING_FLAGS})
endif()

if(MC_SANITIZE)
  target_compile_options(motor_core PUBLIC ${MC_SANITIZE_FLAGS})
  target_link_options(motor_core PUBLIC ${MC_SANITIZE_FLAGS})
endif()

if(NOT MSVC)
  target_link_libraries(motor_core PUBLIC m)
endif()

#-----------------------------------------------------------------------------------------------------------------------
# Host simulation
#-----------------------------------------------------------------------------------------------------------------------

if(MC_BUILD_SIM)
  add_executable(sim_bldc
    ${PROJECT_SOURCE_DIR}/simulation/src/main.c
    ${PROJECT_SOURCE_DIR}/hal/src/hal_sim.c
  )
  target_link_libraries(sim_bldc PRIVATE mc::core)
endif()

#-----------------------------------------------------------------------------------------------------------------------
# Shared libraries for the Python visualizers (host side)
#-----------------------------------------------------------------------------------------------------------------------

if(MC_BUILD_PYTHON_LIBS)
  add_library(svpwm_transform_python_visualizer SHARED
    ${PROJECT_SOURCE_DIR}/utils/src/transform_utils.c
    ${PROJECT_SOURCE_DIR}/utils/src/svpwm.c
    ${PROJECT_SOURCE_DIR}/utils/src/math_utils.c
  )
  target_include_directories(svpwm_transform_python_visualizer PUBLIC ${PROJECT_SOURCE_DIR}/utils/inc)

  add_library(pll_python_visualizer SHARED
    ${PROJECT_SOURCE_DIR}/utils/src/pll.c
    ${PROJECT_SOURCE_DIR}/utils/src/math_utils.c
  )
  target_include_directories(pll_python_visualizer PUBLIC ${PROJECT_SOURCE_DIR}/utils/inc)

  if(NOT MSVC)
    target_link_libraries(svpwm_transform_python_visualizer PRIVATE m)
    target_link_libraries(pll_python_visualizer PRIVATE m)
  endif()
endif()

#-----------------------------------------------------------------------------------------------------------------------
# Unit tests
#-----------------------------------------------------------------------------------------------------------------------

if(MC_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    unity
    GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
    GIT_TAG v2.5.2
  )
  FetchContent_MakeAvailable(unity)

  add_executable(run_tests
    ${PROJECT_SOURCE_DIR}/tests/src/hal_mock.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_helpers.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_main.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_math_utils.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_pid.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_transforms.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_svpwm.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_pll.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_motor.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_field_weakening.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_observer.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_bldc_6step_common.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_bldc_sensored_driver.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_bldc_sensorless_driver.c
    ${PROJECT_SOURCE_DIR}/tests/src/test_foc_sensored_driver.c
  )
  target_include_directories(run_tests PRIVATE ${PROJECT_SOURCE_DIR}/tests/inc)
  target_link_libraries(run_tests PRIVATE mc::core unity)
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(run_tests PRIVATE ${MC_WARNING_FLAGS})
  endif()

  enable_testing()
  add_test(NAME unit_tests COMMAND run_tests)
endif()

#-----------------------------------------------------------------------------------------------------------------------
# Helper targets (top level only)
#-----------------------------------------------------------------------------------------------------------------------

if(MC_IS_TOP_LEVEL)
  find_package(Python3 COMPONENTS Interpreter)
  add_custom_target(doxygen
    COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/doxygen/figures/render_figures.py
    COMMAND doxygen ${PROJECT_SOURCE_DIR}/doxygen/Doxyfile
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Generating documentation..."
  )

  # Only our own folders, the old find .. also reformatted fetched dependencies under build/
  file(GLOB_RECURSE MC_FORMAT_FILES
    ${PROJECT_SOURCE_DIR}/core/*.[ch]
    ${PROJECT_SOURCE_DIR}/utils/*.[ch]
    ${PROJECT_SOURCE_DIR}/hal/*.[ch]
    ${PROJECT_SOURCE_DIR}/simulation/*.[ch]
    ${PROJECT_SOURCE_DIR}/tests/*.[ch]
  )
  add_custom_target(format
    COMMAND clang-format -i -style=file ${MC_FORMAT_FILES}
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Formatting source files..."
  )
endif()
