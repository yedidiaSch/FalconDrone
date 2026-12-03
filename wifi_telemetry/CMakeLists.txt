# FalconDrone WiFi telemetry — ESP32 on the drone: STM32 USART1 (MAVLink) ⇄ WiFi UDP.
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(falcon_wifi_telemetry)
