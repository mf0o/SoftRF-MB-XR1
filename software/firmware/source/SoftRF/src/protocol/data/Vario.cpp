/*
 * VarioHelper.cpp — $PVARIO proprietary NMEA sentence parser
 */

#include <TimeLib.h>
#include "../../../SoftRF.h"      /* shutdown(), SOFTRF_SHUTDOWN_NONE */
#include "../../system/SoC.h"
#include "../../system/Time.h"
#include "../../driver/WiFi.h"
#include "Vario.h"

vario_data_t vario_data;
char         vario_pilot_name[PVARIO_NAME_MAX + 1] = "";
bool         vario_armed = false;

static unsigned long last_fix_ms = 0;

/* PPS-equivalent boundary reference: millis() at the first '$' of each 1-Hz burst.
   The sender emits its sentence(s) aligned to the UTC second boundary, so that first
   byte marks the boundary — baud-independent, and works whether the sender sends a
   single $PVARIO or the legacy $GNRMC/$GNGGA/$PVARIO trio. The T1000 has no PPS
   either and derives FLARM slot timing equivalently in system/Time.cpp Time_loop(). */
static uint32_t vario_burst_start_ms = 0;
static uint32_t vario_last_char_ms   = 0;

/* A gap larger than this between received characters marks the start of a new burst
   (the 1-Hz idle is ~750-990 ms; sentences within a burst arrive back-to-back). */
#define VARIO_BURST_GAP_MS   400

/* UART baud for the vario link. 115200 shrinks a $PVARIO sentence to ~7 ms on the
   wire (vs ~90 ms at 9600), minimizing timing jitter. Sender must match. */
#define VARIO_BAUD           115200

#define VARIO_FIX_TIMEOUT_MS  5000
#define PVARIO_BUF_LEN        96   /* $PVARIO + 31-char name + coords fits in 96 */

bool isValidVarioFix()
{
  return (last_fix_ms > 0) && ((millis() - last_fix_ms) < VARIO_FIX_TIMEOUT_MS);
}

void Vario_setup()
{
  Serial_GNSS_In.begin(VARIO_BAUD, SERIAL_IN_BITS,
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
      /* Anchor to the true UTC second boundary = the start of this burst (its first
         '$', emitted by the sender at the second edge). Using millis() here instead
         (the original code) landed ~240 ms late at 9600 baud, skewing every FLARM
         time slot and hop-channel so slot-strict receivers (Skytraxx) missed us. */
      ref_time_ms = (vario_burst_start_ms != 0) ? vario_burst_start_ms : millis();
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

/* Match a command token (bounded by end-of-string or ',') at the start of s. */
static bool cmd_is(const char *s, const char *name)
{
  size_t n = strlen(name);
  return (strncmp(s, name, n) == 0) && (s[n] == '\0' || s[n] == ',');
}

/* $PVCMD,<command>[,args] — one-shot system commands from the vario.
   (leading '$' and trailing *XX already stripped, checksum verified). */
static void parse_pvcmd(char *payload)
{
  char *cmd = payload + 6;   /* skip "PVCMD," */

  if (cmd_is(cmd, "OFF")) {
    /* Power off: deep sleep to save the vario's battery when FANET/FLARM is not
       wanted. On the ESP32-C3 no wake source is wired, so a power-cycle restarts it. */
    Serial.println(F("Vario: OFF command - deep sleep (power-cycle to restart)"));
    Serial_GNSS_In.println(F("Vario: OFF - shutting down"));
    Serial.flush();
    Serial_GNSS_In.flush();
    shutdown(SOFTRF_SHUTDOWN_NONE);   /* does not return */
  }
  /* Future one-shot commands go here, e.g.:
     else if (cmd_is(cmd, "REBOOT")) reboot(); */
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
    uint32_t now_ms = millis();

    if (c == '$') {
      /* First '$' after an idle gap = start of a new 1-Hz burst, which the sender
         emits at the UTC second boundary. Capture it as the PPS-equivalent time
         reference for FLARM slot timing (used in parse_pvario). */
      if (now_ms - vario_last_char_ms > VARIO_BURST_GAP_MS)
        vario_burst_start_ms = now_ms;
      pos         = 0;
      in_sentence = true;
    }
    vario_last_char_ms = now_ms;

    if (!in_sentence) continue;

    if (c == '\n' || c == '\r') {
      if (pos > 0) {
        buf[pos] = '\0';
        in_sentence = false;

        bool is_pvario = (strncmp(buf, "$PVARIO,", 8) == 0);
        bool is_pvcmd  = (strncmp(buf, "$PVCMD,",  7) == 0);
        if (!is_pvario && !is_pvcmd) { pos = 0; continue; }

        char *star = strrchr(buf, '*');
        if (!star) { pos = 0; continue; }

        uint8_t calc = nmea_xor(buf + 1, star - buf - 1);
        uint8_t recv = (uint8_t) strtol(star + 1, NULL, 16);

        if (calc == recv) {
          *star = '\0';
          if (is_pvario) parse_pvario(buf + 1);
          else           parse_pvcmd(buf + 1);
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
