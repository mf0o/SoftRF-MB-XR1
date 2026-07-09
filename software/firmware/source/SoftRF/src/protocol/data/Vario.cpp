/*
 * VarioHelper.cpp — $PVARIO proprietary NMEA sentence parser
 */

#include <TimeLib.h>
#include "../../system/SoC.h"
#include "../../system/Time.h"
#include "../../driver/WiFi.h"
#include "Vario.h"

vario_data_t vario_data;
char         vario_pilot_name[PVARIO_NAME_MAX + 1] = "";
bool         vario_armed = false;

static unsigned long last_fix_ms = 0;

/* PPS-equivalent boundary reference: millis() when this burst's $G?RMC finished
   arriving. The T1000 has no PPS either and derives FLARM slot timing the same way
   in system/Time.cpp Time_loop() (no-PPS branch). */
static uint32_t vario_rmc_commit_ms = 0;

/* Same constants Time_loop() uses for the no-PPS case (see system/Time.cpp):
   assumed boundary->RMC-commit latency (~one NMEA sentence at 9600 baud) and the
   empirical FLARM-reception adjustment. ref = commit - ASSUMED + ADJ ~= boundary. */
#define VARIO_RMC_ASSUMED_MS  100
#define VARIO_ADJ_FOR_FLARM    25

#define VARIO_FIX_TIMEOUT_MS  5000
#define PVARIO_BUF_LEN        96   /* $PVARIO + 31-char name + coords fits in 96 */

bool isValidVarioFix()
{
  return (last_fix_ms > 0) && ((millis() - last_fix_ms) < VARIO_FIX_TIMEOUT_MS);
}

void Vario_setup()
{
  Serial_GNSS_In.begin(9600, SERIAL_IN_BITS,
                       SOC_GPIO_PIN_ELRS_MAV_RX, SOC_GPIO_PIN_ELRS_MAV_TX);
  last_fix_ms         = 0;
  vario_pilot_name[0] = '\0';
}

static uint8_t nmea_xor(const char *s, int len)
{
  uint8_t c = 0;
  for (int i = 0; i < len; i++) c ^= (uint8_t)s[i];
  return c;
}

static void parse_pvario(char *payload)
{
  /* payload: "PVARIO,unix_time,name,lat,lon,alt,speed,vs,hdg,armed" */
  char *p = payload + 7; /* skip "PVARIO," */

  /* Field 1 — Unix epoch timestamp */
  char *end;
  unsigned long unix_time = strtoul(p, &end, 10);
  if (*end != ',') return;
  if (unix_time > 1000000000UL) {  /* sanity: after 2001-09-09 */
    setTime((time_t) unix_time);
    /* Give RF_loop() the time reference it needs (normally set by GNSS PPS).
       Only update ref_time_ms when the second advances, mimicking PPS. */
    if (unix_time != OurTime) {
      OurTime     = (uint32_t) unix_time;
      /* Anchor to the true UTC second boundary, mirroring the no-PPS correction the
         T1000 uses in Time.cpp: ref_time_ms = RMC_commit - assumed_latency + ADJ.
         The sender emits $G?RMC at the second boundary, so vario_rmc_commit_ms (when
         that sentence finished this burst) is the PPS-equivalent. Bare millis() here
         (the previous code) landed ~240 ms late — after GNRMC+GNGGA+PVARIO at 9600
         baud — skewing every FLARM time slot and hop-channel, so slot-strict
         receivers (Skytraxx) never caught the packets. */
      if (vario_rmc_commit_ms != 0)
        ref_time_ms = vario_rmc_commit_ms - VARIO_RMC_ASSUMED_MS + VARIO_ADJ_FOR_FLARM;
      else
        ref_time_ms = millis();
    }
  }
  p = end + 1;

  /* Field 2 — pilot name */
  char *comma = strchr(p, ',');
  if (!comma) return;
  int name_len = comma - p;
  if (name_len > PVARIO_NAME_MAX) name_len = PVARIO_NAME_MAX;
  strncpy(vario_pilot_name, p, name_len);
  vario_pilot_name[name_len] = '\0';
  p = comma + 1;

  /* Fields 3-8 — lat, lon, alt, speed, vs, hdg */
  float lat, lon, alt, spd, vs, hdg;
  int consumed = 0;
  if (sscanf(p, "%f,%f,%f,%f,%f,%f%n", &lat, &lon, &alt, &spd, &vs, &hdg, &consumed) < 6) return;

  vario_data.latitude  = lat;
  vario_data.longitude = lon;
  vario_data.altitude  = alt;
  vario_data.speed     = spd;
  vario_data.vs        = vs;
  vario_data.heading   = hdg;
  last_fix_ms          = millis();

  /* Field 9 — armed (optional) */
  p += consumed;
  if (*p == ',') {
    vario_armed = (*(p + 1) == '1');
  }
}

void Vario_WiFi_check()
{
  static bool was_armed = false;

  if (!was_armed && vario_armed) {
    WiFi_fini();
    was_armed = true;
    Serial.println(F("Vario: Armed - WiFi shut down"));
  }
  if (was_armed && !vario_armed) {
    was_armed = false;
    Serial.println(F("Vario: Disarmed - reboot to restore WiFi"));
  }
}

void PickVarioFix()
{
  static char    buf[PVARIO_BUF_LEN];
  static uint8_t pos         = 0;
  static bool    in_sentence = false;

  while (Serial_GNSS_In.available() > 0) {
    char c = (char) Serial_GNSS_In.read();

    if (c == '$') {
      pos         = 0;
      in_sentence = true;
    }

    if (!in_sentence) continue;

    if (c == '\n' || c == '\r') {
      if (pos > 0) {
        buf[pos] = '\0';
        in_sentence = false;

        /* Capture the RMC commit time as the PPS-equivalent boundary reference
           (mirrors latest_Commit_Time in Time.cpp). $G?RMC is emitted by the
           sender at the UTC second boundary; parse_pvario() uses this to anchor
           ref_time_ms. Matches "$__RMC" (e.g. $GNRMC, $GPRMC). */
        if (pos >= 6 && buf[3] == 'R' && buf[4] == 'M' && buf[5] == 'C')
          vario_rmc_commit_ms = millis();

        if (strncmp(buf, "$PVARIO,", 8) != 0) { pos = 0; continue; }

        char *star = strrchr(buf, '*');
        if (!star) { pos = 0; continue; }

        uint8_t calc = nmea_xor(buf + 1, star - buf - 1);
        uint8_t recv = (uint8_t) strtol(star + 1, NULL, 16);

        if (calc == recv) {
          *star = '\0';
          parse_pvario(buf + 1);
        }

        pos = 0;
      }
      continue;
    }

    if (pos < PVARIO_BUF_LEN - 1) {
      buf[pos++] = c;
    } else {
      /* overflow — discard and wait for next sentence */
      pos         = 0;
      in_sentence = false;
    }
  }
}
