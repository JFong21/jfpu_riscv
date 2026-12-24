// OpenOCD remote_bitbang server for a Verilator model's JTAG pins.
//
// OpenOCD (adapter driver remote_bitbang) connects to a TCP port and sends one ASCII byte per
// pin change: '0'..'7' set tck/tms/tdi (bit 2/1/0), 'R' asks for tdo ('0' or '1' back),
// 'r'..'u' set trst/srst (ignored: the debug module has its own reset), 'B'/'b' blink (ignored),
// 'Q' quits. The model's TAP samples the pins with its clock (rv32i_dtm), so each command is
// held for `hold` clocks before the next one, which keeps TCK well under clk/8.
//
// Call tick() once per clock, after the clock edge. The server never blocks: with no client, or
// nothing to read, the model just runs on.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <fcntl.h>
#include <unistd.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <sys/socket.h>

struct JtagBitbang {
    int lfd = -1, fd = -1;
    int hold = 4;           // clocks per command
    int wait = 0;
    unsigned poll = 0;
    uint8_t tck = 0, tms = 0, tdi = 0;
    bool quit = false;      // OpenOCD said Q (shutdown)
    uint8_t buf[4096];
    int len = 0, pos = 0;

    void listen_on(int port) {
        lfd = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(lfd, (sockaddr *)&a, sizeof a) || listen(lfd, 1)) { perror("jtag"); exit(2); }
        fcntl(lfd, F_SETFL, O_NONBLOCK);
        printf("JTAG remote_bitbang on 127.0.0.1:%d\n", port);
        fflush(stdout);
    }

    // tdo: the model's jtag_tdo now. Updates tck/tms/tdi for the model to take next
    void tick(int tdo) {
        if (lfd < 0) return;
        if (fd < 0) {
            if ((++poll & 1023) == 0) {
                fd = accept(lfd, nullptr, nullptr);
                if (fd >= 0) {
                    int one = 1;
                    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
                    fcntl(fd, F_SETFL, O_NONBLOCK);
                }
            }
            return;
        }
        if (wait > 0) { wait--; return; }
        if (pos == len) {
            // nothing buffered: look every few clocks, so an idle debugger costs little
            if ((++poll & 15) != 0) return;
            ssize_t n = read(fd, buf, sizeof buf);
            if (n == 0) { close(fd); fd = -1; tck = 0; return; }   // OpenOCD went away
            if (n < 0) return;
            len = (int)n; pos = 0;
        }
        while (pos < len) {
            uint8_t c = buf[pos++];
            if (c >= '0' && c <= '7') {
                int v = c - '0';
                tck = (v >> 2) & 1; tms = (v >> 1) & 1; tdi = v & 1;
                wait = hold;
                return;
            } else if (c == 'R') {
                // OpenOCD reads tdo with TCK low, after the falling edge it asked for has
                // been held: the TAP drove tdo on that edge
                char r = tdo ? '1' : '0';
                ssize_t w = send(fd, &r, 1, MSG_NOSIGNAL); (void)w;
            } else if (c == 'Q') {
                quit = true;
                close(fd); fd = -1;
                return;
            }
            // 'B', 'b', 'r'..'u': nothing to do
        }
    }
};
