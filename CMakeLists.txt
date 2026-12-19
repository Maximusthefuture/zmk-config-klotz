# ZMK v0.2 loads the config repository as a Zephyr module.
if(CONFIG_SHIELD_KLOTZ_LEFT OR CONFIG_SHIELD_KLOTZ_RIGHT)
  target_sources(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/klotz_status.c)
endif()
