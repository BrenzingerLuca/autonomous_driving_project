set(libsocket_INCLUDE_DIRS "/home/maximilianschindler/team23_i2ros_2025/project/build/simulation/libsocket-prefix/src/libsocket/headers")

set(libsocket_BINARY_DIR "/home/maximilianschindler/team23_i2ros_2025/project/build/simulation/libsocket-prefix/src/libsocket-build")

include(${libsocket_BINARY_DIR}/libsocketTargets.cmake)

set(libsocket_LIBRARIES socket++)
