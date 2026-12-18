cmake_minimum_required(VERSION 3.16)

# ONE firmware image for every board and both roles. The role (MPU Sender / Arm Receiver) and the board model
# (YD-ESP32-S3 DevKitC / ESP32-S3-Zero) are chosen at runtime from the web / phone app and stored in NVS.
if(DEFINED APP_NAME)
    set(PROJ_NAME ${APP_NAME})
elseif(DEFINED ENV{APP_NAME})
    set(PROJ_NAME $ENV{APP_NAME})
else()
    set(PROJ_NAME "esp32s3_arm_system")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(${PROJ_NAME})
