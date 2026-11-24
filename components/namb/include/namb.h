#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>

#include <NAM/dsp.h>

namespace nam
{

/* Optional OS-agnostic parallel slice dispatcher. main/ injects FreeRTOS workers. */
using nam_parallel_fn = std::function<void(int begin, int end, void *ctx)>;

void namb_init(void);
void namb_set_parallel_fn(nam_parallel_fn fn);
nam_parallel_fn namb_get_parallel_fn(void);

} // namespace nam

/* Public .namb entry points live in <namb/get_dsp_namb.h>. */
