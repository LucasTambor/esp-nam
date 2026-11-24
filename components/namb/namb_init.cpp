#include "namb.h"

#include "namb_wavenet_a2.h"

namespace nam
{
namespace
{
nam_parallel_fn s_parallel;
}

void namb_set_parallel_fn(nam_parallel_fn fn)
{
    s_parallel = std::move(fn);
}

nam_parallel_fn namb_get_parallel_fn(void)
{
    return s_parallel;
}

void namb_init(void)
{
    namb_register_a2_wavenet_parser();
}

} // namespace nam
