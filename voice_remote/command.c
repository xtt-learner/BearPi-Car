#include <stdio.h>
#include <string.h>

#include "command.h"
#include "config.h"
#include "remote.h"

#define FORWARD_ID 22u
#define BACKWARD_ID 23u
#define STOP_ID 24u
#define QUEUE_CAPACITY 8u
#define EVENT_MAX_AGE_MS 500u

static osMutexId_t inputLock;
static bool online;
static int lastId = -1;
static unsigned int count;
static unsigned int eventCounter;
static struct {
    unsigned int id;
    unsigned int event;
    uint32_t observedAt;
} pending[QUEUE_CAPACITY];

bool VoiceCommandsInit(void)
{
    inputLock = osMutexNew(NULL);
    if (inputLock == NULL) {
        return false;
    }
    eventCounter = 0;
    return true;
}

static bool Accepted(unsigned int id)
{
#if VOICE_FORWARD_ALL
    /* 0 means "no result". Everything else is forwarded and mapped by the PC. */
    return id != 0;
#else
    return id == FORWARD_ID || id == BACKWARD_ID || id == STOP_ID ||
           id == VOICE_LEFT_ID || id == VOICE_RIGHT_ID || id == VOICE_BLUE_CUP_ID;
#endif
}

bool VoiceCommandObserve(unsigned int id, bool queue)
{
    if (inputLock == NULL) {
        return false;
    }
    bool accepted = false;
    osMutexAcquire(inputLock, osWaitForever);
    bool changed = lastId >= 0 && (unsigned int)lastId != id;
    lastId = (int)id;
    if (changed && Accepted(id)) {
        if (!online) {
            printf("[VOICE] ID=%u dropped: Wi-Fi offline\r\n", id);
        } else if (!queue) {
            /* Handled on the handset; only the dedupe state matters. */
            accepted = true;
        } else {
            if (id == STOP_ID) {
                /* Keep distinct stop events and discard commands queued before the stop. */
                unsigned int kept = 0;
                for (unsigned int i = 0; i < count; ++i) {
                    if (pending[i].id == STOP_ID) {
                        pending[kept++] = pending[i];
                    } else {
                        printf("[VOICE] ID=%u dropped: superseded by stop\r\n", pending[i].id);
                    }
                }
                count = kept;
            }
            if (count < QUEUE_CAPACITY) {
                pending[count].id = id;
                pending[count].event = ++eventCounter;
                pending[count].observedAt = osKernelGetTickCount();
                ++count;
                accepted = true;
            } else {
                printf("[VOICE] ID=%u dropped: report queue full\r\n", id);
            }
        }
    }
    osMutexRelease(inputLock);
    return accepted;
}

bool VoiceCommandsOnline(void)
{
    if (inputLock == NULL) {
        return false;
    }
    osMutexAcquire(inputLock, osWaitForever);
    bool value = online;
    osMutexRelease(inputLock);
    return value;
}

void VoiceCommandsSetOnline(bool connected)
{
    if (inputLock == NULL) {
        return;
    }
    osMutexAcquire(inputLock, osWaitForever);
    online = connected;
    if (!online) {
        for (unsigned int i = 0; i < count; ++i) {
            printf("[VOICE] ID=%u dropped: Wi-Fi link lost\r\n", pending[i].id);
        }
        count = 0;
    }
    osMutexRelease(inputLock);
}

unsigned int VoiceCommandTake(unsigned int *event)
{
    if (inputLock == NULL) {
        return 0;
    }
    if (event != NULL) {
        *event = 0;
    }
    osMutexAcquire(inputLock, osWaitForever);
    unsigned int id = 0;
    while (count != 0) {
        id = pending[0].id;
        unsigned int eventId = pending[0].event;
        uint32_t age = osKernelGetTickCount() - pending[0].observedAt;
        --count;
        memmove(pending, pending + 1, count * sizeof(pending[0]));
        if (age < VoiceTicks(EVENT_MAX_AGE_MS)) {
            if (event != NULL) {
                *event = eventId;
            }
            break;
        }
        printf("[VOICE] ID=%u dropped: report expired\r\n", id);
        id = 0;
    }
    osMutexRelease(inputLock);
    return id;
}
