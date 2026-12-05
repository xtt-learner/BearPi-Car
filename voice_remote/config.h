#pragma once

#include "wifi_local.h"

#ifndef VOICE_WIFI_SSID
#define VOICE_WIFI_SSID ""
#endif
#ifndef VOICE_WIFI_PASSWORD
#define VOICE_WIFI_PASSWORD ""
#endif
#ifndef VOICE_BACKEND_IP
#define VOICE_BACKEND_IP ""
#endif
#ifndef VOICE_BACKEND_PORT
#define VOICE_BACKEND_PORT 8766
#endif

/* Zero disables a learned word until its ID has been measured. */
#ifndef VOICE_LEFT_ID
#define VOICE_LEFT_ID 0
#endif
#ifndef VOICE_RIGHT_ID
#define VOICE_RIGHT_ID 0
#endif
#ifndef VOICE_BLUE_CUP_ID
#define VOICE_BLUE_CUP_ID 0
#endif

/* Forward every recognized ID. The gateway decides what each one means, so a
 * new phrase no longer requires rebuilding this firmware. Set to 0 to restore
 * the old six-ID allow list. */
#ifndef VOICE_FORWARD_ALL
#define VOICE_FORWARD_ALL 1
#endif

/* Execute the five basic actions on the handset itself, so voice driving works
 * without a PC. Navigation and macros still belong to the gateway. */
#ifndef VOICE_LOCAL_CONTROL
#define VOICE_LOCAL_CONTROL 1
#endif
#ifndef VOICE_LOCAL_LEVEL
#define VOICE_LOCAL_LEVEL 20
#endif
#ifndef VOICE_FORWARD_MS
#define VOICE_FORWARD_MS 500
#endif
#ifndef VOICE_TURN_MS
#define VOICE_TURN_MS 300
#endif

/* Optional shared secret for POST /voice/command. Empty keeps the current
 * unauthenticated behaviour. */
#ifndef VOICE_TOKEN
#define VOICE_TOKEN ""
#endif

/* Module audio. The vendor examples use volume 4 of 7, mute 0 and a 15 s wake
 * window; the firmware un-mutes explicitly so a previous experiment cannot
 * leave the speaker silent. */
#ifndef VOICE_VOLUME
#define VOICE_VOLUME 7
#endif
#ifndef VOICE_WAKE_SECONDS
#define VOICE_WAKE_SECONDS 15
#endif
/* Play the module's reply audio for each recognized command. */
#ifndef VOICE_REPLY_AUDIO
#define VOICE_REPLY_AUDIO 1
#endif
/* Play the wake prompt once at boot as an audible self-test. */
#ifndef VOICE_BOOT_PROMPT
#define VOICE_BOOT_PROMPT 1
#endif

#if (VOICE_LEFT_ID != 0 && (VOICE_LEFT_ID < 1 || VOICE_LEFT_ID > 255)) || \
    (VOICE_RIGHT_ID != 0 && (VOICE_RIGHT_ID < 1 || VOICE_RIGHT_ID > 255)) || \
    (VOICE_BLUE_CUP_ID != 0 && (VOICE_BLUE_CUP_ID < 1 || VOICE_BLUE_CUP_ID > 255)) || \
    (VOICE_LEFT_ID != 0 && (VOICE_LEFT_ID == 22 || VOICE_LEFT_ID == 23 || VOICE_LEFT_ID == 24)) || \
    (VOICE_RIGHT_ID != 0 && (VOICE_RIGHT_ID == 22 || VOICE_RIGHT_ID == 23 || VOICE_RIGHT_ID == 24)) || \
    (VOICE_BLUE_CUP_ID != 0 && (VOICE_BLUE_CUP_ID == 22 || VOICE_BLUE_CUP_ID == 23 || VOICE_BLUE_CUP_ID == 24)) || \
    (VOICE_LEFT_ID != 0 && VOICE_LEFT_ID == VOICE_RIGHT_ID) || \
    (VOICE_BLUE_CUP_ID != 0 && (VOICE_BLUE_CUP_ID == VOICE_LEFT_ID || VOICE_BLUE_CUP_ID == VOICE_RIGHT_ID))
#error Voice IDs must be distinct 1-255 values (22, 23 and 24 are reserved), or zero.
#endif
#if VOICE_BACKEND_PORT < 1 || VOICE_BACKEND_PORT > 65535
#error Voice backend port must be between 1 and 65535.
#endif
#if VOICE_FORWARD_MS < 100 || VOICE_FORWARD_MS > 2000
#error VOICE_FORWARD_MS must be between 100 and 2000.
#endif
#if VOICE_TURN_MS < 50 || VOICE_TURN_MS > 1000
#error VOICE_TURN_MS must be between 50 and 1000.
#endif
#if VOICE_LOCAL_LEVEL < 1 || VOICE_LOCAL_LEVEL > 30
#error VOICE_LOCAL_LEVEL must be between 1 and 30.
#endif
#if VOICE_VOLUME < 1 || VOICE_VOLUME > 7
#error VOICE_VOLUME must be between 1 and 7.
#endif
#if VOICE_WAKE_SECONDS < 1 || VOICE_WAKE_SECONDS > 255
#error VOICE_WAKE_SECONDS must be between 1 and 255.
#endif
