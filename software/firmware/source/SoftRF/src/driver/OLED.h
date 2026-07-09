/*
 * OLEDHelper.h
 * Copyright (C) 2019-2022 Linar Yusupov
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef OLEDHELPER_H
#define OLEDHELPER_H

#define SSD1306_OLED_I2C_ADDR   0x3C
#define SH1106_OLED_I2C_ADDR    0x3C /* 0x3D */

#if defined(USE_OLED)

#include <U8x8lib.h>
extern U8X8 *u8x8;

#define isTimeToOLED()          (millis() - OLEDTimeMarker > 500)

//byte OLED_setup(void);
void OLED_loop(void);
void OLED_fini(int);
void OLED_info1(void);
void OLED_info2(void);
void OLED_info3(int, char *, char *, char *);
void OLED_Next_Page(void);
void OLED_msg(const char *msg1, const char *msg2);
void OLED_no_msg(void);

#else /* !USE_OLED */

#define isTimeToOLED() false
static inline void OLED_loop(void) {}
static inline void OLED_fini(int x) {}
static inline void OLED_info1(void) {}
static inline void OLED_info2(void) {}
static inline void OLED_info3(int a, char *b, char *c, char *d) {}
static inline void OLED_Next_Page(void) {}
static inline void OLED_msg(const char *a, const char *b) {}
static inline void OLED_no_msg(void) {}

#endif /* USE_OLED */

extern const char *ISO3166_CC[];
extern const char SoftRF_text1[];
extern const char SoftRF_text2[];
extern const char SoftRF_text3[];
extern const char DFLT_text[];
extern const char USER_text[];
extern const char ID_text[];
extern const char PROTOCOL_text[];
extern const char RX_text[];
extern const char TX_text[];

#endif /* OLEDHELPER_H */
