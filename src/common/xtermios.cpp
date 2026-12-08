/*
 * This file is part of the MAVLink Router project
 *
 * Copyright (C) 2017  Intel Corporation. All rights reserved.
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
#include "xtermios.h"

#include <string.h>
#include <termios.h>
#include <unistd.h>

int reset_uart(int fd)
{
    struct termios tc = {};

    if (tcgetattr(fd, &tc) < 0) {
        return -1;
    }

    /* Put UART in known state: it's the equivalent of "sane" in stty */
    tc.c_cflag = CREAD;

    tc.c_iflag |= BRKINT | ICRNL | IMAXBEL;
    tc.c_iflag &= ~(INLCR | IGNCR | IUTF8 | IXOFF | IUCLC | IXANY);

    tc.c_oflag |= OPOST | ONLCR;
    tc.c_oflag &= ~(OLCUC | OCRNL | ONLRET | OFILL | OFDEL | NL0 | CR0 | TAB0 | BS0 | VT0 | FF0);

    tc.c_lflag |= ISIG | ICANON | IEXTEN | ECHO | ECHOE | ECHOK | ECHOCTL | ECHOKE;
    tc.c_lflag &= ~(ECHONL | NOFLSH | XCASE | TOSTOP | ECHOPRT);

    /*
     * special characters to their default values (see termios(3)), set by
     * name so that the size and order of c_cc don't matter; the others
     * (VTIME, VMIN, VEOL, VEOL2, ...) are 0
     */
    memset(tc.c_cc, 0, sizeof(tc.c_cc));
    tc.c_cc[VINTR] = 03;
    tc.c_cc[VQUIT] = 034;
    tc.c_cc[VERASE] = 0177;
    tc.c_cc[VKILL] = 025;
    tc.c_cc[VEOF] = 04;
    tc.c_cc[VSTART] = 021;
    tc.c_cc[VSTOP] = 023;
    tc.c_cc[VSUSP] = 032;
    tc.c_cc[VREPRINT] = 022;
    tc.c_cc[VDISCARD] = 017;
    tc.c_cc[VWERASE] = 027;
    tc.c_cc[VLNEXT] = 026;

    if (tcsetattr(fd, TCSANOW, &tc) < 0) {
        return -1;
    }

    cfsetspeed(&tc, B1200);

    if (tcsetattr(fd, TCSANOW, &tc) < 0) {
        return -1;
    }

    return 0;
}

int flush_uart(int fd)
{
    return tcflush(fd, TCIOFLUSH);
}
