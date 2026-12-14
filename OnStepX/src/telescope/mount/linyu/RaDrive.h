#pragma once
#include <stddef.h>
#include "../../../lib/commands/CommandErrors.h"

void linyuInitRa();
bool linyuRaReady();
bool linyuRaLink();
CommandError linyuCalibrateRa();
void linyuCancelRaCalibration();
bool linyuRaTrackingAllowed();
CommandError linyuSetHome();
bool linyuRaDiagnostic(char selector, char* reply, size_t size);
