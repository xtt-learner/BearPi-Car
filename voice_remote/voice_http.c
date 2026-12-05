#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "config.h"
#include "remote.h"

/* One deadline covers connect, send and receipt of the HTTP status line. */
#define REQUEST_MS 180u
#define REPLY_BYTES 192u

static bool WaitSocket(int fd, bool writing, uint32_t started)
{
    uint32_t elapsed = osKernelGetTickCount() - started;
    uint32_t limit = VoiceTicks(REQUEST_MS);
    if (elapsed >= limit) {
        return false;
    }
    unsigned long micros =
        (unsigned long)(limit - elapsed) * 1000000ul / osKernelGetTickFreq();
    struct timeval timeout = { (long)(micros / 1000000ul), (long)(micros % 1000000ul) };
    fd_set ready;
    FD_ZERO(&ready);
    FD_SET(fd, &ready);
    return select(fd + 1, writing ? NULL : &ready, writing ? &ready : NULL, NULL, &timeout) > 0;
}

static bool OpenConnection(int fd, uint32_t started)
{
    unsigned long nonblocking = 1;
    if (lwip_ioctl(fd, FIONBIO, &nonblocking) != 0) {
        return false;
    }
    struct sockaddr_in address = {0};
    address.sin_family = AF_INET;
    address.sin_port = htons(VOICE_BACKEND_PORT);
    address.sin_addr.s_addr = inet_addr(VOICE_BACKEND_IP);
    if (connect(fd, (const struct sockaddr *)&address, sizeof(address)) == 0) {
        return true;
    }
    if (errno != EINPROGRESS || !WaitSocket(fd, true, started)) {
        return false;
    }
    int error = 0;
    socklen_t length = sizeof(error);
    return getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length) == 0 && error == 0;
}

static bool SendRequest(int fd, const char *path, const char *body,
                        const char *contentType, uint32_t started)
{
    char auth[64] = "";
    if (VOICE_TOKEN[0] != '\0' && strcmp(path, "/voice/command") == 0) {
        snprintf(auth, sizeof(auth), "X-Voice-Token: %s\r\n", VOICE_TOKEN);
    }
    const char *extra = strcmp(path, "/control") == 0 ? "X-Car-Control: 1\r\n" : "";
    char request[256];
    int length = snprintf(request, sizeof(request),
        "POST %s HTTP/1.1\r\nHost: %s:%u\r\n%s%sContent-Type: %s\r\n"
        "Content-Length: %u\r\nConnection: close\r\n\r\n%s",
        path, VOICE_BACKEND_IP, (unsigned int)VOICE_BACKEND_PORT, auth, extra,
        contentType, (unsigned int)strlen(body), body);
    if (length <= 0 || (size_t)length >= sizeof(request)) {
        return false;
    }
    int sent = 0;
    while (sent < length && WaitSocket(fd, true, started)) {
        int count = send(fd, request + sent, (size_t)(length - sent), 0);
        if (count <= 0) {
            return false;
        }
        sent += count;
    }
    return sent == length;
}

static int BodyLength(const char *reply)
{
    const char *header = strstr(reply, "Content-Length:");
    if (header == NULL) {
        return 0;
    }
    header += 15;
    while (*header == ' ' || *header == '\t') {
        ++header;
    }
    int value = 0;
    while (*header >= '0' && *header <= '9') {
        value = value * 10 + (*header++ - '0');
        if (value > (int)REPLY_BYTES) {
            return (int)REPLY_BYTES;
        }
    }
    return value;
}

static int ReceiveResponse(int fd, char *reply, size_t cap, uint32_t started)
{
    char data[REPLY_BYTES];
    size_t received = 0;
    data[0] = '\0';
    char *body = NULL;
    int status = -1;
    int expected = 0;

    while (received < sizeof(data) - 1 && WaitSocket(fd, false, started)) {
        int count = recv(fd, data + received, sizeof(data) - 1 - received, 0);
        if (count <= 0) {
            break;
        }
        received += (size_t)count;
        data[received] = '\0';

        if (body == NULL) {
            char *end = strstr(data, "\r\n\r\n");
            if (end == NULL) {
                continue;
            }
            if (end - data < 12 || strncmp(data, "HTTP/1.", 7) != 0 ||
                (data[7] != '0' && data[7] != '1') || data[8] != ' ' ||
                data[9] < '1' || data[9] > '5' ||
                data[10] < '0' || data[10] > '9' ||
                data[11] < '0' || data[11] > '9' || (end != data + 12 && data[12] != ' ')) {
                return -1;
            }
            status = (data[9] - '0') * 100 + (data[10] - '0') * 10 + (data[11] - '0');
            body = end + 4;
            expected = BodyLength(data);
        }
        size_t have = received - (size_t)(body - data);
        if (expected == 0 || have >= (size_t)expected) {
            break;
        }
    }

    if (body == NULL) {
        return -1;
    }
    if (reply != NULL && cap > 0) {
        size_t have = received - (size_t)(body - data);
        size_t copy = have < cap - 1 ? have : cap - 1;
        memcpy(reply, body, copy);
        reply[copy] = '\0';
    }
    return status;
}

int VoiceHttpPost(const char *path, const char *body, const char *contentType,
                  char *reply, size_t cap, const char **error)
{
    if (reply != NULL && cap > 0) {
        reply[0] = '\0';
    }
    uint32_t started = osKernelGetTickCount();
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        *error = "socket";
        return -1;
    }
    int status = -1;
    if (!OpenConnection(fd, started)) {
        *error = "connect";
    } else if (!SendRequest(fd, path, body, contentType, started)) {
        *error = "send";
    } else {
        status = ReceiveResponse(fd, reply, cap, started);
        *error = status < 0 ? "response missing, invalid or timed out" : NULL;
    }
    closesocket(fd);
    return status;
}

int VoicePostCommand(unsigned int id, unsigned int event, const char **error)
{
    char body[48];
    int length = event != 0
        ? snprintf(body, sizeof(body), "{\"command_id\":%u,\"event_id\":%u}", id, event)
        : snprintf(body, sizeof(body), "{\"command_id\":%u}", id);
    char reply[64];
    if (length <= 0 || (size_t)length >= sizeof(body)) {
        *error = "body";
        return -1;
    }
    return VoiceHttpPost("/voice/command", body, "application/json",
                         reply, sizeof(reply), error);
}

int VoicePostControl(const char *body, char *reply, size_t cap, const char **error)
{
    return VoiceHttpPost("/control", body, "text/plain", reply, cap, error);
}
