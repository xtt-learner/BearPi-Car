#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "command.h"
#include "config.h"
#include "remote.h"
#include "voice_control.h"

/* In-place turns use a lower level than straight moves. */
#define TURN_LEVEL 18

static osMutexId_t lock;
static unsigned int pendingId;
static volatile bool cancelLocal;

static bool Basic(unsigned int id)
{
    if (id == 22 || id == 23) {
        return true;
    }
    if (VOICE_LEFT_ID != 0 && id == VOICE_LEFT_ID) {
        return true;
    }
    if (VOICE_RIGHT_ID != 0 && id == VOICE_RIGHT_ID) {
        return true;
    }
    return false;
}

bool VoiceLocalWants(unsigned int id)
{
#if VOICE_LOCAL_CONTROL
    return VoiceCommandsOnline() && Basic(id);
#else
    (void)id;
    return false;
#endif
}

void VoiceLocalDispatch(unsigned int id)
{
#if VOICE_LOCAL_CONTROL
    if (lock == NULL) {
        return;
    }
    if (id == 24) {
        /* Stop is forwarded as well; here we only abort the local pulse. */
        cancelLocal = true;
        return;
    }
    if (!Basic(id)) {
        return;
    }
    osMutexAcquire(lock, osWaitForever);
    pendingId = id;
    osMutexRelease(lock);
#else
    (void)id;
#endif
}

static bool ParseSession(const char *reply, char *out, size_t cap)
{
    const char *p = strstr(reply, "\"session\"");
    if (p == NULL) {
        return false;
    }
    p = strchr(p, ':');
    if (p == NULL) {
        return false;
    }
    ++p;
    while (*p == ' ' || *p == '\t' || *p == '"') {
        ++p;
    }
    size_t count = 0;
    while (*p >= '0' && *p <= '9' && count + 1 < cap) {
        out[count++] = *p++;
    }
    out[count] = '\0';
    return count > 0;
}

static void Execute(unsigned int id)
{
    const char *error = NULL;
    char reply[64];
    int status = VoicePostControl("arm", reply, sizeof(reply), &error);
    if (status != 200) {
        printf("[LOCAL] arm refused HTTP=%d\r\n", status);
        return;
    }

    char session[12];
    if (!ParseSession(reply, session, sizeof(session))) {
        printf("[LOCAL] no session in reply\r\n");
        VoicePostControl("stop", NULL, 0, &error);
        return;
    }

    int left = VOICE_LOCAL_LEVEL;
    int right = VOICE_LOCAL_LEVEL;
    unsigned int duration = VOICE_FORWARD_MS;
    if (id == 23) {
        left = -left;
        right = -right;
    } else if (VOICE_LEFT_ID != 0 && id == VOICE_LEFT_ID) {
        left = -TURN_LEVEL;
        right = TURN_LEVEL;
        duration = VOICE_TURN_MS;
    } else if (VOICE_RIGHT_ID != 0 && id == VOICE_RIGHT_ID) {
        left = TURN_LEVEL;
        right = -TURN_LEVEL;
        duration = VOICE_TURN_MS;
    }

    cancelLocal = false;
    unsigned int sequence = 0;
    uint32_t end = osKernelGetTickCount() + VoiceTicks(duration);
    printf("[LOCAL] ID=%u wheels=(%d,%d) %ums\r\n", id, left, right, duration);
    while (!cancelLocal && (int32_t)(end - osKernelGetTickCount()) > 0) {
        char body[56];
        snprintf(body, sizeof(body), "drive %s %u %d %d", session, ++sequence, left, right);
        if (VoicePostControl(body, NULL, 0, &error) != 200) {
            printf("[LOCAL] drive failed: %s\r\n", error != NULL ? error : "http");
            break;
        }
        osDelay(VoiceTicks(100));
    }
    VoicePostControl("stop", NULL, 0, &error);
    printf("[LOCAL] ID=%u stopped\r\n", id);
}

static void LocalTask(void *argument)
{
    (void)argument;
    for (;;) {
        unsigned int id = 0;
        osMutexAcquire(lock, osWaitForever);
        id = pendingId;
        pendingId = 0;
        osMutexRelease(lock);
        if (id != 0) {
            Execute(id);
        } else {
            osDelay(VoiceTicks(20));
        }
    }
}

void VoiceLocalStart(void)
{
#if VOICE_LOCAL_CONTROL
    lock = osMutexNew(NULL);
    if (lock == NULL) {
        printf("[LOCAL] mutex failed\r\n");
        return;
    }
    const osThreadAttr_t attributes = {
        .name = "VoiceLocal",
        .stack_size = 4096,
        .priority = osPriorityNormal,
    };
    if (osThreadNew(LocalTask, NULL, &attributes) == NULL) {
        printf("[LOCAL] thread failed\r\n");
    }
#endif
}
