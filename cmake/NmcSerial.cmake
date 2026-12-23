include(CheckCXXSourceCompiles)

function(zebra_zero_check_nmc_serial library result)
  set(CMAKE_REQUIRED_LIBRARIES "${library}")
  unset(_nmc_serial_works CACHE)
  check_cxx_source_compiles("
    namespace serial { class Serial { public: void setBaudrate(unsigned int); }; }
    int main() {
      serial::Serial device;
      device.setBaudrate(9600);
      return 0;
    }
  " _nmc_serial_works)
  set(${result} "${_nmc_serial_works}" PARENT_SCOPE)
endfunction()

function(zebra_zero_link_nmc_serial target nmc_library)
  set(NMC_SERIAL_LIBRARY "" CACHE FILEPATH
    "C++ serial library used by the optional NMC serial adapter")
  if(NMC_SERIAL_LIBRARY)
    zebra_zero_check_nmc_serial("${NMC_SERIAL_LIBRARY}" compatible)
    if(NOT compatible)
      message(FATAL_ERROR
        "NMC_SERIAL_LIBRARY does not provide serial::Serial: ${NMC_SERIAL_LIBRARY}")
    endif()
    target_link_libraries(${target} PRIVATE "${NMC_SERIAL_LIBRARY}")
    return()
  endif()

  get_filename_component(nmc_library_dir "${nmc_library}" DIRECTORY)
  get_filename_component(serial_root "${nmc_library_dir}/../../serial" ABSOLUTE)
  foreach(directory IN ITEMS "${serial_root}" "${serial_root}/lib"
      "${serial_root}/build" "${serial_root}/build/lib"
      "${serial_root}/build/serial" "${serial_root}/devel/lib" "")
    unset(_zebra_zero_serial_candidate CACHE)
    unset(_zebra_zero_serial_candidate)
    if(directory)
      find_library(_zebra_zero_serial_candidate NAMES serial PATHS "${directory}" NO_DEFAULT_PATH)
    else()
      find_library(_zebra_zero_serial_candidate NAMES serial)
    endif()
    if(_zebra_zero_serial_candidate)
      zebra_zero_check_nmc_serial("${_zebra_zero_serial_candidate}" compatible)
      if(compatible)
        target_link_libraries(${target} PRIVATE "${_zebra_zero_serial_candidate}")
        unset(_zebra_zero_serial_candidate CACHE)
        return()
      endif()
      message(STATUS "Ignoring incompatible serial library: ${_zebra_zero_serial_candidate}")
    endif()
  endforeach()
  unset(_zebra_zero_serial_candidate CACHE)
endfunction()
