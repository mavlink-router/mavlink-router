/*
 * This file is part of the MAVLink Router project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * QNX builds: names the Linux code paths use, defined here in terms of what
 * the QNX headers declare. Included in every file after config.h.
 */
#pragma once

#include <stddef.h>
#include <string.h>

/* src/main.cpp prints the program's short name in its help text */
extern char *__progname;
#define program_invocation_short_name __progname

/* zero a buffer, as BSD and glibc do */
static inline void bzero(void *s, size_t n)
{
    memset(s, 0, n);
}

/* like strchr(), but returns the end of the string when c is not found */
static inline char *strchrnul(const char *s, int c)
{
    while (*s != '\0' && *s != (char)c) {
        s++;
    }
    return (char *)s;
}

/* sockets are set non-blocking only: no signal-driven I/O */
#define FASYNC 0

/* the IPv6 multicast join, under its RFC 3493 name */
#define IPV6_ADD_MEMBERSHIP IPV6_JOIN_GROUP

/* src/common/xtermios.cpp clears it in c_lflag; 0 clears nothing */
#define ECHOPRT 0
