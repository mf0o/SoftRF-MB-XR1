/*
 * VarioHelper.h — $PVARIO proprietary NMEA sentence parser
 *
 * Receives position and pilot name from a vario over serial.
 * Sentence format (sent by vario at each fix):
 *   $PVARIO,unix_time,name,lat,lon,alt,speed,vs,hdg,armed*XX\r\n
 *             |        |    |   |   |   |     |   |   |
 *             |        |    |   |   |   |     |   |   0=disarmed 1=armed
 *             |        |    |   |   |   |     |   degrees 0-360
 *             |        |    |   |   |   |     m/s (+climb/-sink)
 *             |        |    |   |   |   km/h
 *             |        |    |   |   m MSL
 *             |        |    decimal degrees (signed)
 *             |        max 31 chars
 *             Unix epoch seconds (UTC)
 *
 * System commands (one-shot) use a separate sentence:
 *   $PVCMD,<command>[,args]*XX\r\n
 *     OFF  — power off (deep sleep). On the ESP32-C3 a power-cycle restarts it.
 *   (extensible: add REBOOT/etc. in parse_pvcmd())
 */

#ifndef VARIOHELPER_H
#define VARIOHELPER_H

#define PVARIO_NAME_MAX 31

typedef struct {
  float latitude;
  float longitude;
  float altitude;  /* m MSL                      */
  float speed;     /* km/h                        */
  float vs;        /* m/s, positive = climbing    */
  float heading;   /* degrees 0-360               */
} vario_data_t;

extern vario_data_t vario_data;
extern char         vario_pilot_name[PVARIO_NAME_MAX + 1];
extern bool         vario_armed;

bool isValidVarioFix();
void Vario_setup();
void PickVarioFix();
void Vario_WiFi_check();

#endif /* VARIOHELPER_H */
