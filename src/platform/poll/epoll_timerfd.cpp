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
 * epoll and timerfd on poll(): see src/platform/README.md.
 *
 * - An epoll instance is an open /dev/null (so that close() works) and an
 *   interest list kept here. epoll_wait() runs poll() on the list.
 * - A timerfd is one end of a stream socket pair. epoll_wait() writes 8
 *   bytes (the value 1) into the other end when the timer is due and the
 *   previous ones have been read (with MSG_NOSIGNAL: a timer closed by its
 *   user only fails the write, and is then forgotten), and waits no longer
 *   than the earliest due time of the timers in its list.
 * - A descriptor closed without EPOLL_CTL_DEL leaves the list at the next
 *   epoll_wait() (poll() reports it as POLLNVAL), and EPOLL_CTL_ADD of a
 *   descriptor number still in the list replaces the entry: epoll forgets a
 *   descriptor when it is closed, so that number may have been closed and
 *   reused.
 * - Instances and timers are recognised by descriptor number and by
 *   fstat() device and inode, so a number that was closed and reused for
 *   another file is not mistaken for them.
 * - epoll_ctl() from another thread during an epoll_wait() takes effect at
 *   the next epoll_wait().
 */

#include <sys/epoll.h>
#include <sys/timerfd.h>

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <mutex>
#include <vector>

namespace {

const uint64_t NSEC_PER_SEC_ = 1000000000ULL;
const uint64_t NSEC_PER_MSEC_ = 1000000ULL;

struct FileId {
    dev_t dev;
    ino_t ino;
};

struct Interest {
    int fd;
    uint32_t events;
    epoll_data_t data;
};

struct Instance {
    int epfd;
    FileId id;
    std::vector<Interest> list;
    size_t next; // where the next epoll_wait() starts looking, for fairness
};

struct Timer {
    int rfd; // returned to the caller
    int wfd; // the other end, written by epoll_wait()
    FileId id;
    clockid_t clock;
    uint64_t due_ns;    // 0: disarmed
    uint64_t period_ns; // 0: fires once
    uint64_t fired_ns;  // due time of the last expiry written, to report timers in order
    bool closed;        // the user's end is gone
};

std::mutex lock;
std::vector<Instance> instances;
std::vector<Timer> timers;

bool file_id(int fd, FileId *id)
{
    struct stat st;

    if (fstat(fd, &st) < 0) {
        return false;
    }
    id->dev = st.st_dev;
    id->ino = st.st_ino;
    return true;
}

bool same_file(int fd, const FileId &id)
{
    FileId now;
    return file_id(fd, &now) && now.dev == id.dev && now.ino == id.ino;
}

uint64_t now_ns(clockid_t clock)
{
    struct timespec ts;

    clock_gettime(clock, &ts);
    return (uint64_t)ts.tv_sec * NSEC_PER_SEC_ + (uint64_t)ts.tv_nsec;
}

uint64_t to_ns(const struct timespec &ts)
{
    return (uint64_t)ts.tv_sec * NSEC_PER_SEC_ + (uint64_t)ts.tv_nsec;
}

struct timespec to_timespec(uint64_t ns)
{
    struct timespec ts;
    ts.tv_sec = (time_t)(ns / NSEC_PER_SEC_);
    ts.tv_nsec = (long)(ns % NSEC_PER_SEC_);
    return ts;
}

bool readable_now(int fd)
{
    struct pollfd p = {};
    p.fd = fd;
    p.events = POLLIN;
    return poll(&p, 1, 0) > 0 && (p.revents & POLLIN);
}

Instance *find_instance(int epfd)
{
    for (auto &inst : instances) {
        if (inst.epfd == epfd) {
            return same_file(epfd, inst.id) ? &inst : nullptr;
        }
    }
    return nullptr;
}

// Drops timers whose read end was closed (or closed and reused). Lock held.
void forget_closed_timers()
{
    for (auto it = timers.begin(); it != timers.end();) {
        if (it->closed || !same_file(it->rfd, it->id)) {
            close(it->wfd);
            it = timers.erase(it);
        } else {
            ++it;
        }
    }
}

Timer *find_timer(int fd)
{
    forget_closed_timers();
    for (auto &t : timers) {
        if (t.rfd == fd) {
            return &t;
        }
    }
    return nullptr;
}

const Timer *timer_of(int fd)
{
    for (const auto &t : timers) {
        if (t.rfd == fd) {
            return &t;
        }
    }
    return nullptr;
}

bool in_list(const Instance &inst, int fd)
{
    for (const auto &i : inst.list) {
        if (i.fd == fd) {
            return true;
        }
    }
    return false;
}

// Writes an expiry into each due timer's socket and moves its due time on.
// Lock held.
void fire_due_timers()
{
    for (auto &t : timers) {
        if (t.due_ns == 0) {
            continue;
        }
        uint64_t now = now_ns(t.clock);
        if (t.due_ns > now) {
            continue;
        }
        // like timerfd, the descriptor stays readable until read: write only
        // when the previous expiry has been read
        if (!readable_now(t.rfd)) {
            uint64_t one = 1;
            if (send(t.wfd, &one, sizeof(one), MSG_NOSIGNAL) == (ssize_t)sizeof(one)) {
                t.fired_ns = t.due_ns;
            } else if (errno == EPIPE || errno == ECONNRESET) {
                t.due_ns = 0; // closed by its user; forget_closed_timers() drops it
                t.closed = true;
                continue;
            }
        }
        if (t.period_ns == 0) {
            t.due_ns = 0;
        } else {
            // the next due time on the original schedule, after now
            uint64_t missed = (now - t.due_ns) / t.period_ns + 1;
            t.due_ns += missed * t.period_ns;
        }
    }
}

// Milliseconds until the earliest armed timer in this list is due
// (rounded up), or -1 if none. Lock held.
int ms_to_next_timer(const Instance &inst)
{
    int64_t best = -1;

    for (const auto &t : timers) {
        if (t.due_ns == 0 || !in_list(inst, t.rfd)) {
            continue;
        }
        uint64_t now = now_ns(t.clock);
        int64_t ms = t.due_ns <= now
            ? 0
            : (int64_t)((t.due_ns - now + NSEC_PER_MSEC_ - 1) / NSEC_PER_MSEC_);
        if (best < 0 || ms < best) {
            best = ms;
        }
    }
    return best > INT_MAX ? INT_MAX : (int)best;
}

short to_poll(uint32_t events)
{
    short p = 0;
    if (events & EPOLLIN) {
        p |= POLLIN;
    }
    if (events & EPOLLPRI) {
        p |= POLLPRI;
    }
    if (events & EPOLLOUT) {
        p |= POLLOUT;
    }
    return p;
}

uint32_t to_epoll(short revents, uint32_t wanted)
{
    uint32_t e = 0;
    if (revents & POLLIN) {
        e |= EPOLLIN;
    }
    if (revents & POLLPRI) {
        e |= EPOLLPRI;
    }
    if (revents & POLLOUT) {
        e |= EPOLLOUT;
    }
    if (revents & POLLERR) {
        e |= EPOLLERR;
    }
    if (revents & POLLHUP) {
        // after a hang-up a read returns end of file: report it to a reader too
        e |= EPOLLHUP | (wanted & EPOLLIN);
    }
    return e & (wanted | EPOLLERR | EPOLLHUP);
}

} // namespace

int epoll_create1(int flags)
{
    if (flags & ~EPOLL_CLOEXEC) {
        errno = EINVAL;
        return -1;
    }

    int fd = open("/dev/null", O_RDONLY | ((flags & EPOLL_CLOEXEC) ? O_CLOEXEC : 0));
    if (fd < 0) {
        return -1;
    }

    Instance inst = {};
    inst.epfd = fd;
    if (!file_id(fd, &inst.id)) {
        int e = errno;
        close(fd);
        errno = e;
        return -1;
    }

    std::lock_guard<std::mutex> guard(lock);
    // an earlier instance with this number was closed
    instances.erase(std::remove_if(instances.begin(),
                                   instances.end(),
                                   [fd](const Instance &i) { return i.epfd == fd; }),
                    instances.end());
    instances.push_back(inst);
    return fd;
}

int epoll_ctl(int epfd, int op, int fd, struct epoll_event *event)
{
    std::lock_guard<std::mutex> guard(lock);

    Instance *inst = find_instance(epfd);
    if (inst == nullptr || fd < 0 || fcntl(fd, F_GETFD) < 0) {
        errno = EBADF;
        return -1;
    }
    if (fd == epfd) {
        errno = EINVAL;
        return -1;
    }
    if (op == EPOLL_CTL_ADD || op == EPOLL_CTL_MOD) {
        if (event == nullptr) {
            errno = EFAULT;
            return -1;
        }
        if (event->events & (EPOLLET | EPOLLONESHOT | EPOLLEXCLUSIVE)) {
            errno = EINVAL;
            return -1;
        }
    }

    auto it = std::find_if(inst->list.begin(), inst->list.end(), [fd](const Interest &i) {
        return i.fd == fd;
    });

    switch (op) {
    case EPOLL_CTL_ADD:
        if (it != inst->list.end()) {
            // still listed: closed without EPOLL_CTL_DEL and the number reused
            it->events = event->events;
            it->data = event->data;
        } else {
            inst->list.push_back({fd, event->events, event->data});
        }
        return 0;
    case EPOLL_CTL_MOD:
        if (it == inst->list.end()) {
            errno = ENOENT;
            return -1;
        }
        it->events = event->events;
        it->data = event->data;
        return 0;
    case EPOLL_CTL_DEL:
        if (it == inst->list.end()) {
            errno = ENOENT;
            return -1;
        }
        inst->list.erase(it);
        return 0;
    default:
        errno = EINVAL;
        return -1;
    }
}

int epoll_wait(int epfd, struct epoll_event *events, int maxevents, int timeout)
{
    if (events == nullptr) {
        errno = EFAULT;
        return -1;
    }
    if (maxevents <= 0) {
        errno = EINVAL;
        return -1;
    }

    const uint64_t start = now_ns(CLOCK_MONOTONIC);

    for (;;) {
        std::vector<struct pollfd> pfds;
        int wait;

        {
            std::lock_guard<std::mutex> guard(lock);
            Instance *inst = find_instance(epfd);
            if (inst == nullptr) {
                errno = EBADF;
                return -1;
            }

            forget_closed_timers();
            fire_due_timers();

            wait = timeout;
            if (timeout > 0) {
                uint64_t spent_ms = (now_ns(CLOCK_MONOTONIC) - start) / NSEC_PER_MSEC_;
                wait = spent_ms >= (uint64_t)timeout ? 0 : timeout - (int)spent_ms;
            }
            int next = ms_to_next_timer(*inst);
            if (next >= 0 && (wait < 0 || next < wait)) {
                wait = next;
            }

            pfds.reserve(inst->list.size());
            for (const auto &i : inst->list) {
                struct pollfd p = {};
                p.fd = i.fd;
                p.events = to_poll(i.events);
                pfds.push_back(p);
            }
        }

        int r = poll(pfds.data(), pfds.size(), wait);
        if (r < 0) {
            return -1; // errno from poll(), EINTR among others
        }

        int n = 0;
        {
            std::lock_guard<std::mutex> guard(lock);
            Instance *inst = find_instance(epfd);
            if (inst == nullptr) {
                errno = EBADF;
                return -1;
            }

            std::vector<int> closed;
            std::vector<uint64_t> order; // per result: timer due time, or UINT64_MAX
            const size_t count = pfds.size();
            size_t last = SIZE_MAX;

            for (size_t k = 0; r > 0 && k < count; k++) {
                const size_t j = (inst->next + k) % count;
                const struct pollfd &p = pfds[j];
                if (p.revents == 0) {
                    continue;
                }
                if (p.revents & POLLNVAL) {
                    closed.push_back(p.fd);
                    continue;
                }
                // the list may have changed since poll() started
                auto it = std::find_if(inst->list.begin(),
                                       inst->list.end(),
                                       [&p](const Interest &i) { return i.fd == p.fd; });
                if (it == inst->list.end()) {
                    continue;
                }
                uint32_t e = to_epoll(p.revents, it->events);
                if (e == 0 || n == maxevents) {
                    continue;
                }
                events[n].events = e;
                events[n].data = it->data;
                const Timer *t = timer_of(p.fd);
                order.push_back(t != nullptr ? t->fired_ns : UINT64_MAX);
                n++;
                last = j;
            }

            for (int fd : closed) {
                inst->list.erase(std::remove_if(inst->list.begin(),
                                                inst->list.end(),
                                                [fd](const Interest &i) { return i.fd == fd; }),
                                 inst->list.end());
            }
            if (last != SIZE_MAX && !inst->list.empty()) {
                inst->next = (last + 1) % inst->list.size();
            }

            // timers first, in the order they were due; the rest as found
            if (n > 1) {
                std::vector<size_t> idx((size_t)n);
                for (size_t i = 0; i < idx.size(); i++) {
                    idx[i] = i;
                }
                std::stable_sort(idx.begin(), idx.end(), [&order](size_t a, size_t b) {
                    return order[a] < order[b];
                });
                std::vector<struct epoll_event> sorted;
                for (size_t i : idx) {
                    sorted.push_back(events[i]);
                }
                std::copy(sorted.begin(), sorted.end(), events);
            }
        }

        if (n > 0) {
            return n;
        }
        if (timeout == 0
            || (timeout > 0
                && (now_ns(CLOCK_MONOTONIC) - start) / NSEC_PER_MSEC_ >= (uint64_t)timeout)) {
            return 0;
        }
        // woken for a timer, or only closed descriptors were reported: go round again
    }
}

int timerfd_create(int clockid, int flags)
{
    if ((clockid != CLOCK_MONOTONIC && clockid != CLOCK_REALTIME)
        || (flags & ~(TFD_NONBLOCK | TFD_CLOEXEC))) {
        errno = EINVAL;
        return -1;
    }

    int p[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, p) < 0) {
        return -1;
    }

    // p[1] is ours: never blocks, never inherited
    fcntl(p[1], F_SETFL, fcntl(p[1], F_GETFL) | O_NONBLOCK);
    fcntl(p[1], F_SETFD, FD_CLOEXEC);
    if (flags & TFD_NONBLOCK) {
        fcntl(p[0], F_SETFL, fcntl(p[0], F_GETFL) | O_NONBLOCK);
    }
    if (flags & TFD_CLOEXEC) {
        fcntl(p[0], F_SETFD, FD_CLOEXEC);
    }

    Timer t = {};
    t.rfd = p[0];
    t.wfd = p[1];
    t.clock = (clockid_t)clockid;
    if (!file_id(p[0], &t.id)) {
        int e = errno;
        close(p[0]);
        close(p[1]);
        errno = e;
        return -1;
    }

    std::lock_guard<std::mutex> guard(lock);
    // a timer listed under this number was closed: the number is new again
    for (auto it = timers.begin(); it != timers.end();) {
        if (it->rfd == p[0]) {
            close(it->wfd);
            it = timers.erase(it);
        } else {
            ++it;
        }
    }
    forget_closed_timers();
    timers.push_back(t);
    return p[0];
}

int timerfd_settime(int fd, int flags, const struct itimerspec *new_value,
                    struct itimerspec *old_value)
{
    if (new_value == nullptr) {
        errno = EFAULT;
        return -1;
    }
    if ((flags & ~TFD_TIMER_ABSTIME) || new_value->it_value.tv_nsec < 0
        || new_value->it_value.tv_nsec >= (long)NSEC_PER_SEC_ || new_value->it_interval.tv_nsec < 0
        || new_value->it_interval.tv_nsec >= (long)NSEC_PER_SEC_) {
        errno = EINVAL;
        return -1;
    }

    std::lock_guard<std::mutex> guard(lock);
    Timer *t = find_timer(fd);
    if (t == nullptr) {
        errno = EINVAL;
        return -1;
    }

    const uint64_t now = now_ns(t->clock);
    if (old_value != nullptr) {
        old_value->it_value = to_timespec(t->due_ns > now ? t->due_ns - now : (t->due_ns ? 1 : 0));
        old_value->it_interval = to_timespec(t->period_ns);
    }

    // like timerfd, setting the timer discards the expirations not yet read
    uint64_t discard;
    while (readable_now(t->rfd) && read(t->rfd, &discard, sizeof(discard)) > 0) {
    }

    const uint64_t value = to_ns(new_value->it_value);
    t->period_ns = to_ns(new_value->it_interval);
    if (value == 0) {
        t->due_ns = 0;
    } else {
        t->due_ns = (flags & TFD_TIMER_ABSTIME) ? value : now + value;
    }
    return 0;
}
