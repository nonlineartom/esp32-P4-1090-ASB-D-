#pragma once

#include <stdbool.h>

/*
 * Start the configured ESP32-C6-backed network interface.
 * Automatic mode tries station first and falls back to the local access point.
 * The caller must initialise esp_netif and the default event loop first.
 */
bool receiver_wifi_start(void);
