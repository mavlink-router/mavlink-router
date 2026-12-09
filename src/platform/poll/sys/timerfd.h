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
 * timerfd on poll(), for systems without sys/timerfd.h (see
 * src/platform/README.md). A timer's expirations are written to it from
 * inside epoll_wait() of src/platform/poll: the descriptor becomes readable
 * only while some thread waits there, and read() returns 1, not the number
 * of expirations. The functions are renamed so they never clash with a C
 * library's own timerfd.
 */
#pragma once

#include <fcntl.h>
#include <time.h>

#define TFD_NONBLOCK      O_NONBLOCK
#define TFD_CLOEXEC       O_CLOEXEC
#define TFD_TIMER_ABSTIME 1

#define timerfd_create  mavlink_router_timerfd_create
#define timerfd_settime mavlink_router_timerfd_settime

int timerfd_create(int clockid, int flags);
int timerfd_settime(int fd, int flags, const struct itimerspec *new_value,
                    struct itimerspec *old_value);
