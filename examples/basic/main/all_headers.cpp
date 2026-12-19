// Includes every public header, so the ESP-IDF build in CI compiles each of
// them with the Xtensa toolchain at the SDK's default C++ dialect, not only
// the ones main.cpp uses. It defines nothing.

#include <embedded_sensor_codecs/aht2x.h>
#include <embedded_sensor_codecs/bme280.h>
#include <embedded_sensor_codecs/bme68x.h>
#include <embedded_sensor_codecs/bmp3xx.h>
#include <embedded_sensor_codecs/bmp5xx.h>
#include <embedded_sensor_codecs/bosch_common.h>
#include <embedded_sensor_codecs/bosch_identify.h>
#include <embedded_sensor_codecs/climate_common.h>
#include <embedded_sensor_codecs/climate_identify.h>
#include <embedded_sensor_codecs/ens160.h>
#include <embedded_sensor_codecs/hdc1080.h>
#include <embedded_sensor_codecs/i2c_scan.h>
#include <embedded_sensor_codecs/ltr553.h>
#include <embedded_sensor_codecs/max17048.h>
#include <embedded_sensor_codecs/mhz19.h>
#include <embedded_sensor_codecs/module.h>
#include <embedded_sensor_codecs/pms_frame.h>
#include <embedded_sensor_codecs/pms_status.h>
#include <embedded_sensor_codecs/scd30.h>
#include <embedded_sensor_codecs/scd4x.h>
#include <embedded_sensor_codecs/sen5x.h>
#include <embedded_sensor_codecs/sen6x.h>
#include <embedded_sensor_codecs/senseair_s8.h>
#include <embedded_sensor_codecs/sensirion_0x69.h>
#include <embedded_sensor_codecs/sensirion_crc.h>
#include <embedded_sensor_codecs/sfa30.h>
#include <embedded_sensor_codecs/sgp4x.h>
#include <embedded_sensor_codecs/sht2x.h>
#include <embedded_sensor_codecs/sht3x.h>
#include <embedded_sensor_codecs/sht4x.h>
#include <embedded_sensor_codecs/sps30.h>
#include <embedded_sensor_codecs/version.h>
