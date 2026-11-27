# Pure protocol logic: no ESP-IDF dependencies, so it can also be built for host tests.
idf_component_register(SRCS "gvret.c" "slcan.c"
                       INCLUDE_DIRS "include")
