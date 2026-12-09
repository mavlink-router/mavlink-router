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
 * QNX builds: the Linux UART code in src/endpoint.cpp uses struct termios2,
 * the TCGETS2/TCSETS2 requests, and BOTHER to put the baud rate in c_ispeed
 * and c_ospeed. Here these names map to struct termios and TCGETS/TCSETS;
 * set_speed() writes the baud rate into c_ispeed and c_ospeed as on Linux,
 * and BOTHER and CBAUD are 0. Hardware flow control (CRTSCTS) sets IHFLOW
 * and OHFLOW.
 */
#pragma once

#include <sys/ioctl.h>
#include <termios.h>

#define termios2 termios
#define TCGETS2  TCGETS
#define TCSETS2  TCSETS
#define BOTHER   0
#define CBAUD    0
#define CRTSCTS  (IHFLOW | OHFLOW)
