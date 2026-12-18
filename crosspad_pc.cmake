# The simulator's and the browser twin's build of the SDR app: no radio there,
# so the receiver is a model of the band (port/pc/). Included by crosspad-pc's
# CMakeLists.txt; src/ is globbed there like every app's.
list(APPEND MAIN_SOURCES "${CMAKE_CURRENT_LIST_DIR}/port/pc/sdr_radio_sim.cpp")
