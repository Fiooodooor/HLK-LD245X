#pragma once

// Keep the test assertions active in optimized builds as well.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
