#pragma once
#include "physnet.h"

namespace qfit {
CV *load_model(const char *model, const char *rbf_path);
int cmd_eco(int argc, char **argv);
} // namespace qfit
