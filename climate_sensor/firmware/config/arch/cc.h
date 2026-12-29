/* Compiler settings for lwIP. */
#ifndef ARCH_CC_H
#define ARCH_CC_H

#include <stdint.h>
#include <stdlib.h>

void fatal_error(const char *where, int line);

#define LWIP_PLATFORM_DIAG(x)
#define LWIP_PLATFORM_ASSERT(x) fatal_error("lwIP: " x, __LINE__)
#define LWIP_RAND() ((uint32_t)rand())

#endif
