// SPDX-License-Identifier: MIT
// esp_scope mesh command surface: root sends "scope.*" text commands,
// the node answers with a compact one-line status/result text.
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Returns true when the command was recognized. On success *err == ESP_OK and
// `result` carries the one-line answer (empty if no room was given).
bool scope_handle_command(const char *text, esp_err_t *err, char *result,
			  size_t result_size);

// V1 mesh text command entry point (legacy broadcast path): logs the reply.
void scope_handle_text(const char *text);

// Console CLI task (stage-1 command set: help/scan/cfg/cap/dump/mon).
void scope_cli_task(void *argument);

#ifdef __cplusplus
}
#endif
