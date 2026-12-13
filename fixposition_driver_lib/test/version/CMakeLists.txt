cmake_minimum_required(VERSION 3.16)
project(driver_version_probe NONE)
find_package(fixposition_driver_lib ${REQUESTED_VERSION} EXACT REQUIRED
             PATHS "${PROBE_PREFIX}" NO_DEFAULT_PATH)
message(STATUS "Found ${fixposition_driver_lib_VERSION} at ${fixposition_driver_lib_DIR}")
