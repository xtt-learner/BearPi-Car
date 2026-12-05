#pragma once

#include <stdbool.h>

bool VoiceLocalWants(unsigned int id);
void VoiceLocalDispatch(unsigned int id);
void VoiceLocalStart(void);
