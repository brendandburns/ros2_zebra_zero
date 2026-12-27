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

function(zebra_zero_check_nmc_link nmc_library serial_library result)
  set(CMAKE_REQUIRED_INCLUDES "${NMC_INCLUDE_DIR}")
  set(CMAKE_REQUIRED_LIBRARIES "${nmc_library}")
  if(serial_library)
    list(APPEND CMAKE_REQUIRED_LIBRARIES "${serial_library}")
  endif()
  unset(_nmc_link_works CACHE)
  check_cxx_source_compiles("
    #include <nmc/driver.h>
    int main() {
      nmc::Nmc bus(\"/dev/null\");
      return 0;
    }
  " _nmc_link_works)
  set(${result} "${_nmc_link_works}" PARENT_SCOPE)
endfunction()

function(zebra_zero_link_nmc_serial target nmc_library)
  set(NMC_SERIAL_LIBRARY "" CACHE FILEPATH
    "C++ serial library used by the optional NMC serial adapter")
  if(NMC_SERIAL_LIBRARY)
    zebra_zero_check_nmc_serial("${NMC_SERIAL_LIBRARY}" compatible)
    if(compatible)
      zebra_zero_check_nmc_link("${nmc_library}" "${NMC_SERIAL_LIBRARY}" compatible)
    endif()
    if(NOT compatible)
      message(FATAL_ERROR
        "NMC_LIBRARY cannot be linked with NMC_SERIAL_LIBRARY: ${NMC_SERIAL_LIBRARY}")
    endif()
    target_link_libraries(${target} PRIVATE "${NMC_SERIAL_LIBRARY}")
    return()
  endif()

  zebra_zero_check_nmc_link("${nmc_library}" "" compatible)
  if(compatible)
    return()
  endif()

  get_filename_component(nmc_library_dir "${nmc_library}" DIRECTORY)
  get_filename_component(serial_root "${nmc_library_dir}/../../serial" ABSOLUTE)
  foreach(directory IN ITEMS "${nmc_library_dir}" "${serial_root}" "${serial_root}/lib"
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
        zebra_zero_check_nmc_link("${nmc_library}" "${_zebra_zero_serial_candidate}" compatible)
      endif()
      if(compatible)
        target_link_libraries(${target} PRIVATE "${_zebra_zero_serial_candidate}")
        unset(_zebra_zero_serial_candidate CACHE)
        return()
      endif()
      message(STATUS "Ignoring incompatible serial library: ${_zebra_zero_serial_candidate}")
    endif()
  endforeach()
  unset(_zebra_zero_serial_candidate CACHE)
  message(FATAL_ERROR
    "NMC_LIBRARY cannot be linked. If it uses the optional serial adapter, "
    "set NMC_SERIAL_LIBRARY to the compatible C++ serial library, or rebuild "
    "NMC with its native POSIX serial backend. See the CMake error log for details.")
endfunction()
