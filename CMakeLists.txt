# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(dofbot_i2c)

target_include_directories(app PRIVATE 
    src/dofbot_i2c.h
    src/lwm2m_client_app.h
    src/lwm2m_app_utils.h)
    
target_sources(app PRIVATE src/main.c)
target_sources(app PRIVATE src/dofbot_i2c.c)
target_sources(app PRIVATE src/lwm2m_client_app.c)
target_sources(app PRIVATE src/servo_object.c)

