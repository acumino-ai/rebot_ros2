cmake_minimum_required(VERSION 3.18)
project(motorbridge_vendor NONE)

find_package(ament_cmake REQUIRED)

# Prebuilt motorbridge C ABI (libmotor_abi), pinned by version and SHA256.
# Offline builds: pass -DMOTORBRIDGE_ARCHIVE=/path/to/motorbridge-abi-<tag>-linux-<arch>.tar.gz
set(MOTORBRIDGE_VERSION "0.6.1")
set(MOTORBRIDGE_SHA256_x86_64 "19a4e2fbe1025ea4fa8ccc84ff92697508bdfc66247c73e4e6b31dd43e112a61")
set(MOTORBRIDGE_SHA256_aarch64 "d2b56ce73372cd1f49158dbb0323bb111eab9baaa470451c7144a18deff07520")
set(MOTORBRIDGE_ARCHIVE "" CACHE FILEPATH "Local motorbridge ABI archive to use instead of downloading")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  set(_arch x86_64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
  set(_arch aarch64)
else()
  message(FATAL_ERROR "motorbridge_vendor: no prebuilt motorbridge ABI for '${CMAKE_SYSTEM_PROCESSOR}'")
endif()

set(_name "motorbridge-abi-v${MOTORBRIDGE_VERSION}-linux-${_arch}")
set(_sha256 "${MOTORBRIDGE_SHA256_${_arch}}")
set(_root "${CMAKE_CURRENT_BINARY_DIR}/${_name}")

if(NOT EXISTS "${_root}/lib/libmotor_abi.so")
  if(MOTORBRIDGE_ARCHIVE)
    set(_archive "${MOTORBRIDGE_ARCHIVE}")
    file(SHA256 "${_archive}" _actual)
    if(NOT _actual STREQUAL _sha256)
      message(FATAL_ERROR "motorbridge_vendor: ${_archive} has SHA256 ${_actual}, expected ${_sha256}")
    endif()
  else()
    set(_archive "${CMAKE_CURRENT_BINARY_DIR}/${_name}.tar.gz")
    set(_url "https://github.com/motorbridge/motorbridge/releases/download/v${MOTORBRIDGE_VERSION}/${_name}.tar.gz")
    message(STATUS "motorbridge_vendor: downloading ${_url}")
    file(DOWNLOAD "${_url}" "${_archive}"
      EXPECTED_HASH SHA256=${_sha256}
      TLS_VERIFY ON
      STATUS _status
    )
    list(GET _status 0 _code)
    if(NOT _code EQUAL 0)
      list(GET _status 1 _message)
      message(FATAL_ERROR "motorbridge_vendor: download failed: ${_message}")
    endif()
  endif()
  file(ARCHIVE_EXTRACT INPUT "${_archive}" DESTINATION "${CMAKE_CURRENT_BINARY_DIR}")
endif()

install(FILES "${_root}/include/motor_abi.h"
  DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY "${_root}/include/motorbridge"
  DESTINATION include/${PROJECT_NAME}
)
install(FILES "${_root}/lib/libmotor_abi.so"
  DESTINATION lib
)
install(FILES LICENSE.motorbridge
  DESTINATION share/${PROJECT_NAME}
)

ament_package(CONFIG_EXTRAS cmake/motorbridge_vendor-extras.cmake)
