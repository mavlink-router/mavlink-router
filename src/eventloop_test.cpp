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
 * Tests of the event loop itself (Mainloop): descriptors in the loop, one
 * modified and one removed while it runs, timeouts, many descriptors at once,
 * and signals arriving while it waits. They run against whichever epoll and
 * timerfd the build uses (-Depoll=system or -Depoll=poll).
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "common/util.h"
#include "mainloop.h"

namespace {

void set_nonblock(int fd)
{
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
}

usec_t ms_since(usec_t start)
{
    return (now_usec() - start) / USEC_PER_MSEC;
}

/*
 * One end of a socket pair, watched by the loop; the test writes into the
 * other end. Counts reads and "can write" calls.
 */
class Peer : public Pollable {
public:
    int other = -1;
    int reads = 0;
    std::string data;
    int canwrites = 0;
    bool registered = false;
    std::function<void(Peer &)> on_read;

    Peer()
    {
        int sv[2];
        EXPECT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv));
        fd = sv[0];
        other = sv[1];
        set_nonblock(fd);
        set_nonblock(other);
    }

    ~Peer() override
    {
        // a descriptor leaves the loop before it is closed
        if (registered) {
            Mainloop::get_instance().remove_fd(fd);
        }
        close(other);
    }

    int add(int events)
    {
        int r = Mainloop::get_instance().add_fd(fd, this, events);
        registered = r == 0;
        return r;
    }

    int remove()
    {
        int r = Mainloop::get_instance().remove_fd(fd);
        if (r == 0) {
            registered = false;
        }
        return r;
    }

    void send(const char *s) const { EXPECT_EQ((ssize_t)strlen(s), write(other, s, strlen(s))); }

    int handle_read() override
    {
        char buf[256];
        ssize_t n = read(fd, buf, sizeof(buf));
        if (n > 0) {
            reads++;
            data.append(buf, (size_t)n);
        }
        if (on_read) {
            on_read(*this);
        }
        return n > 0 ? (int)n : 0;
    }

    bool handle_canwrite() override
    {
        canwrites++;
        return false; // nothing more to write: the loop drops EPOLLOUT
    }

    bool is_critical() override { return false; }
};

class EventLoopTest : public ::testing::Test {
protected:
    Mainloop *loop = nullptr;
    usec_t start = 0;

    void SetUp() override
    {
        // a loop that stops hearing its descriptors would wait for ever: end
        // the test program instead (SIGALRM's default action)
        alarm(30);
        loop = &Mainloop::init();
        loop->open();
        start = now_usec();
    }

    void TearDown() override
    {
        Mainloop::teardown();
        alarm(0);
    }

    void exit_at(uint32_t ms, int code = 0)
    {
        loop->add_timeout(
            ms,
            [this, code](void *) {
                loop->request_exit(code);
                return false;
            },
            nullptr);
    }
};

} // namespace

TEST_F(EventLoopTest, AddModifyRemoveDescriptors)
{
    Peer a, b, c;
    ASSERT_EQ(0, a.add(EPOLLIN));
    ASSERT_EQ(0, b.add(EPOLLIN));
    ASSERT_EQ(0, c.add(EPOLLIN));
    a.send("a1");
    b.send("b1");

    // unknown descriptors are refused
    Peer stranger;
    EXPECT_EQ(-1, loop->mod_fd(stranger.fd, &stranger, EPOLLIN));
    EXPECT_EQ(-1, loop->remove_fd(stranger.fd));

    int a_reads_at_remove = -1, b_reads_at_remove = -1, c_canwrites_at_mod = -1;

    // 60 ms: both were read once; B leaves the loop, then both get more data
    loop->add_timeout(
        60,
        [&](void *) {
            a_reads_at_remove = a.reads;
            b_reads_at_remove = b.reads;
            EXPECT_EQ(0, b.remove());
            a.send("a2");
            b.send("b2");
            return false;
        },
        nullptr);

    // 120 ms: C asks for "can write" as well; its handler says it has nothing
    // more to write, so the loop must drop EPOLLOUT again after one call
    loop->add_timeout(
        120,
        [&](void *) {
            c_canwrites_at_mod = c.canwrites;
            EXPECT_EQ(0, loop->mod_fd(c.fd, &c, EPOLLIN | EPOLLOUT));
            return false;
        },
        nullptr);

    // 180 ms: C, back to EPOLLIN only, still gets data; the test ends when
    // C has read it
    loop->add_timeout(
        180,
        [&](void *) {
            c.send("c1");
            return false;
        },
        nullptr);
    c.on_read = [this](Peer &p) {
        if (p.data == "c1") {
            loop->request_exit(0);
        }
    };

    exit_at(3000, -1); // only if "c1" is never read
    EXPECT_EQ(0, loop->loop());

    EXPECT_EQ(1, a_reads_at_remove);
    EXPECT_EQ(1, b_reads_at_remove);
    EXPECT_EQ("a1a2", a.data);
    EXPECT_EQ("b1", b.data); // removed: "b2" never read
    EXPECT_EQ(0, c_canwrites_at_mod);
    EXPECT_EQ(1, c.canwrites);
    EXPECT_EQ("c1", c.data);
}

TEST_F(EventLoopTest, TimeoutsFireInOrderAndNotEarly)
{
    struct Fired {
        int id;
        usec_t at_ms;
    };
    std::vector<Fired> fired;
    auto once = [&](int id) {
        return [&fired, id, this](void *) {
            fired.push_back({id, ms_since(start)});
            return false; // one-shot
        };
    };

    // added out of order
    loop->add_timeout(90, once(90), nullptr);
    loop->add_timeout(30, once(30), nullptr);
    loop->add_timeout(60, once(60), nullptr);

    // a periodic timeout, disarmed with mod_timeout(t, 0) at 110 ms
    int ticks = 0, ticks_at_disarm = -1;
    Timeout *tick = loop->add_timeout(
        20,
        [&ticks](void *) {
            ticks++;
            return true;
        },
        nullptr);
    loop->add_timeout(
        110,
        [&, tick](void *) {
            ticks_at_disarm = ticks;
            loop->mod_timeout(tick, 0);
            return false;
        },
        nullptr);

    // one timeout deletes another before it is due
    bool deleted_fired = false;
    Timeout *victim = loop->add_timeout(
        80,
        [&deleted_fired](void *) {
            deleted_fired = true;
            return false;
        },
        nullptr);
    loop->add_timeout(
        40,
        [&, victim](void *) {
            loop->del_timeout(victim);
            return false;
        },
        nullptr);

    exit_at(200);
    EXPECT_EQ(0, loop->loop());

    ASSERT_EQ(3U, fired.size());
    EXPECT_EQ(30, fired[0].id);
    EXPECT_EQ(60, fired[1].id);
    EXPECT_EQ(90, fired[2].id);
    for (const auto &f : fired) {
        EXPECT_GE(f.at_ms, (usec_t)f.id) << "timeout " << f.id << " fired early";
    }
    EXPECT_FALSE(deleted_fired);
    // at most one tick per period; none after the disarm
    EXPECT_GE(ticks_at_disarm, 1);
    EXPECT_LE(ticks_at_disarm, 110 / 20);
    EXPECT_EQ(ticks_at_disarm, ticks);
}

TEST_F(EventLoopTest, ManyDescriptors)
{
    const int count = 150;
    std::vector<std::unique_ptr<Peer>> peers;
    for (int i = 0; i < count; i++) {
        peers.emplace_back(new Peer);
        ASSERT_EQ(0, peers.back()->add(EPOLLIN));
    }
    for (int i = 0; i < count; i++) {
        peers[i]->send(std::to_string(i).c_str());
    }

    int all_read_at_ms = -1;
    int done = 0;
    for (auto &p : peers) {
        p->on_read = [&](Peer &) {
            if (++done == count) {
                all_read_at_ms = (int)ms_since(start);
                loop->request_exit(0);
            }
        };
    }
    exit_at(3000, -1); // only if something is never read

    EXPECT_EQ(0, loop->loop());
    EXPECT_GE(all_read_at_ms, 0);
    for (int i = 0; i < count; i++) {
        EXPECT_EQ(1, peers[i]->reads) << "descriptor " << i;
        EXPECT_EQ(std::to_string(i), peers[i]->data);
    }
}

namespace {
std::atomic<int> usr1_count{0};
void on_usr1(int)
{
    usr1_count++;
}
} // namespace

TEST_F(EventLoopTest, SignalWithoutRestartDoesNotStopTheLoop)
{
    struct sigaction sa = {};
    sa.sa_handler = on_usr1; // no SA_RESTART: the wait returns EINTR
    sigaction(SIGUSR1, &sa, nullptr);
    usr1_count = 0;

    Peer p;
    ASSERT_EQ(0, p.add(EPOLLIN));

    pthread_t self = pthread_self();
    int other = p.other;
    std::thread sender([self, other]() {
        usleep(30 * 1000);
        pthread_kill(self, SIGUSR1);
        usleep(30 * 1000);
        pthread_kill(self, SIGUSR1);
        usleep(40 * 1000);
        EXPECT_EQ(1, write(other, "x", 1)); // read only if the loop is still going
    });

    // the test ends when both the data and the timeout have come
    int timeout_fired_at = -1;
    auto exit_when_done = [&]() {
        if (timeout_fired_at >= 0 && p.data == "x") {
            loop->request_exit(0);
        }
    };
    p.on_read = [&](Peer &) { exit_when_done(); };
    loop->add_timeout(
        150,
        [&](void *) {
            timeout_fired_at = (int)ms_since(start);
            exit_when_done();
            return false;
        },
        nullptr);
    exit_at(3000, -1); // only if one of them never comes

    EXPECT_EQ(0, loop->loop());
    sender.join();
    signal(SIGUSR1, SIG_DFL);

    EXPECT_EQ(2, usr1_count.load());
    EXPECT_EQ("x", p.data);
    EXPECT_GE(timeout_fired_at, 150);
}

TEST_F(EventLoopTest, TerminationSignalEndsAnIdleWait)
{
    // nothing to do but the loop's own 5 s statistics timeout: only the
    // signal can end this wait early
    pthread_t self = pthread_self();
    std::thread sender([self]() {
        usleep(50 * 1000);
        pthread_kill(self, SIGTERM);
    });

    EXPECT_EQ(0, loop->loop());
    int ended_at = (int)ms_since(start);
    sender.join();

    EXPECT_GE(ended_at, 50);
    EXPECT_LT(ended_at, 2000) << "the loop waited on after SIGTERM";
}
