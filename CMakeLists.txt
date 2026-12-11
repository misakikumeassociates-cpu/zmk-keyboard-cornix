# Module-level build hook (zephyr/module.yml: build.cmake = .).
# Exists so code can compile for boards that are not cornix_* (the XIAO dongle).
# Nothing here is built unless CONFIG_CORNIX_DONGLE_STATUS_HID is set, so the
# cornix_* builds (which compile boards/jzf/cornix/CMakeLists.txt) are unchanged.
if(CONFIG_CORNIX_DONGLE_STATUS_HID)
  zephyr_library()
  zephyr_library_sources(src/cornix_dongle_status_hid.c)
  zephyr_library_include_directories(${APPLICATION_SOURCE_DIR}/include)
endif()
