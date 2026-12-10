// Body controller broadcasts. Telltale bitmask on 0x420 every 100 ms,
// little-endian 32-bit; bit order follows the car-can-proxy contract (bits
// 0-11 legacy lamps, 12-19 EV/hybrid lamps). The second lamp word on 0x421
// the same way (contract 1.3, bits 0-13). Steering-wheel buttons on 0x5C1
// every 50 ms: d0 held mask, d1 event counter, d2-d4 the last three events
// newest first (button | press << 4), the layout the contract's 0x417 uses.
#include "State.h"
#include "Threads.h"

#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdio>

void telltale_broadcaster(std::string node)
{
    int sockfd;
    struct sockaddr_can addr;
    struct ifreq ifr;
    if ((sockfd = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) { perror("CAN socket creation failed (telltales)"); return; }
    strcpy(ifr.ifr_name, node.c_str());
    ioctl(sockfd, SIOCGIFINDEX, &ifr);
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sockfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) { perror("CAN socket bind failed (telltales)"); close(sockfd); return; }
    unsigned tick = 0;
    while (g_running)
    {
        struct can_frame frame;
        memset(&frame, 0, sizeof(frame));
        uint32_t tt, tt2;
        uint8_t btn[5];
        {
            std::lock_guard<std::mutex> lock(g_state.mutex);
            tt = g_state.telltales;
            tt2 = g_state.telltales2;
            btn[0] = (uint8_t)(g_state.buttonsHeld & 0x3F);
            btn[1] = (uint8_t)g_state.buttonCounter;
            btn[2] = g_state.buttonEvents[0]; btn[3] = g_state.buttonEvents[1]; btn[4] = g_state.buttonEvents[2];
        }
        auto send = [&](canid_t id, uint32_t word) {
            frame.can_id = id;
            frame.can_dlc = 8;
            memset(frame.data, 0, sizeof frame.data);
            frame.data[0] = word & 0xFF;
            frame.data[1] = (word >> 8) & 0xFF;
            frame.data[2] = (word >> 16) & 0xFF;
            frame.data[3] = (word >> 24) & 0xFF;
            if (write(sockfd, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame))
                perror("Write (telltales)");
        };
        if (tick++ % 2 == 0) {
            send(0x420, tt);
            send(0x421, tt2);
        }
        frame.can_id = 0x5C1;
        frame.can_dlc = 8;
        memset(frame.data, 0, sizeof frame.data);
        memcpy(frame.data, btn, sizeof btn);
        if (write(sockfd, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame))
            perror("Write (buttons)");
        usleep(50000);
    }
    close(sockfd);
}
