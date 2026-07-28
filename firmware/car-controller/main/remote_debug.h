#ifndef REMOTE_DEBUG_H
#define REMOTE_DEBUG_H

#include <stddef.h>

typedef void (*cmd_handler_t)(const char *line, char *reply, size_t reply_len);

void remote_debug_init(cmd_handler_t handler);

#endif
