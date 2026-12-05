#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "cmsis_os2.h"

static inline uint32_t VoiceTicks(uint32_t milliseconds)
{
    return (milliseconds * osKernelGetTickFreq() + 999u) / 1000u;
}

void VoiceRemoteStart(void);

/* Generic POST used for both the mailbox and the car's /control endpoint. */
int VoiceHttpPost(const char *path, const char *body, const char *contentType,
                  char *reply, size_t cap, const char **error);
int VoicePostCommand(unsigned int id, unsigned int event, const char **error);
int VoicePostControl(const char *body, char *reply, size_t cap, const char **error);
