#pragma once

#include <stdbool.h>
#include <stdint.h>

bool VoiceCommandsInit(void);
bool VoiceCommandObserve(unsigned int id, bool queue);
bool VoiceCommandsOnline(void);
void VoiceCommandsSetOnline(bool online);
unsigned int VoiceCommandTake(unsigned int *event);
