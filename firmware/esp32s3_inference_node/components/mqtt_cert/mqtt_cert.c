#include "mqtt_cert.h"

extern const char ca_crt_start[] asm("_binary_ca_crt_start");

const char *MQTT_BROKER_CA = ca_crt_start;
