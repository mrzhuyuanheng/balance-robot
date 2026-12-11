#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(expression)                                                                          \
    do                                                                                             \
    {                                                                                              \
        if (!(expression))                                                                         \
        {                                                                                          \
            std::fprintf(stderr, "%s:%d: FAIL %s\n", __FILE__, __LINE__, #expression);             \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

inline bool near(float actual, float expected)
{
    return std::isfinite(actual) && std::fabs(actual - expected) < 0.0001f;
}
