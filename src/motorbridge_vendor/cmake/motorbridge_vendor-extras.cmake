# Imported target for the vendored motorbridge C ABI:
#   target_link_libraries(<target> PRIVATE motorbridge_vendor::motor_abi)
# libmotor_abi.so carries no SONAME; IMPORTED_NO_SONAME makes CMake link it by name
# so dependents record "libmotor_abi.so" (resolved through LD_LIBRARY_PATH) rather
# than this install's absolute path.
if(NOT TARGET motorbridge_vendor::motor_abi)
  get_filename_component(_motorbridge_vendor_prefix "${motorbridge_vendor_DIR}/../../.." ABSOLUTE)
  add_library(motorbridge_vendor::motor_abi SHARED IMPORTED)
  set_target_properties(motorbridge_vendor::motor_abi PROPERTIES
    IMPORTED_LOCATION "${_motorbridge_vendor_prefix}/lib/libmotor_abi.so"
    IMPORTED_NO_SONAME TRUE
    INTERFACE_INCLUDE_DIRECTORIES "${_motorbridge_vendor_prefix}/include/motorbridge_vendor"
  )
  unset(_motorbridge_vendor_prefix)
endif()
