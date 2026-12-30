cmake_minimum_required(VERSION 3.22)
project(dauernav_core VERSION 0.1.0 LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(DAUERNAV_ENABLE_SANITIZERS "Compila com AddressSanitizer e UndefinedBehaviorSanitizer" OFF)

add_library(dauernav_core
  src/ackermann.cpp
  src/geometry.cpp
)
add_library(dauernav_core::dauernav_core ALIAS dauernav_core)

target_compile_features(dauernav_core PUBLIC cxx_std_20)
set_target_properties(dauernav_core PROPERTIES
  CXX_STANDARD 20
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(dauernav_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_compile_options(dauernav_core PRIVATE
  -Wall
  -Wextra
  -Wpedantic
  -Werror
  -Wconversion
  -Wsign-conversion
  -Wshadow
)

if(DAUERNAV_ENABLE_SANITIZERS)
  target_compile_options(dauernav_core PUBLIC
    -fsanitize=address,undefined
    -fno-omit-frame-pointer
    -fno-sanitize-recover=all
  )
  target_link_options(dauernav_core PUBLIC
    -fsanitize=address,undefined
    -fno-sanitize-recover=all
  )
endif()

if(BUILD_TESTING)
  find_package(GTest REQUIRED)

  add_executable(dauernav_core_tests
    test/ackermann_tests.cpp
  )
  target_link_libraries(dauernav_core_tests PRIVATE
    dauernav_core::dauernav_core
    GTest::gtest_main
  )
  target_compile_options(dauernav_core_tests PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
    -Wconversion
    -Wsign-conversion
    -Wshadow
  )
  add_test(NAME dauernav_core_tests COMMAND dauernav_core_tests)
endif()

install(TARGETS dauernav_core
  EXPORT dauernav_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(DIRECTORY include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(EXPORT dauernav_coreTargets
  FILE dauernav_coreTargets.cmake
  NAMESPACE dauernav_core::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/dauernav_core
)

configure_package_config_file(
  cmake/dauernav_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/dauernav_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/dauernav_core
)

write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/dauernav_coreConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/dauernav_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/dauernav_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/dauernav_core
)
