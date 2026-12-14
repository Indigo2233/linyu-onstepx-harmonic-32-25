#pragma once

#include <stddef.h>
#include "../../../lib/commands/CommandErrors.h"

void linyuInitDecHome();
bool linyuDecHomeReady();
void linyuDecHomeStatus(char* reply, size_t size);
void linyuCancelDecHome();
CommandError linyuRetryDecHome();
