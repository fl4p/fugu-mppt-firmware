#pragma once
#include_next <sdkconfig.h>
// no I2C HS controller: the test drives the plain Wire path
#undef CONFIG_IDF_TARGET_ESP32S3
