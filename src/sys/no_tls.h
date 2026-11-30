#pragma once

#include "sdkconfig.h"

#if CONFIG_ESP_TLS_CUSTOM_STACK
// registers a TLS stack that refuses TLS, so plain TCP through esp-tls stays silent
void noTlsRegister();
#endif
