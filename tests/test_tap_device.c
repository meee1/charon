// MIT License; Copyright (c) 2027 Charon contributors.
// Exercise real TAP parsing/delivery using a datagram socket instead of a TUN fd.
#include <assert.h>
#include <sys/socket.h>
#include <time.h>
#include "../tap_device.c"

static int tcp_calls;
int do_tcp_subs(uint8_t *buffer, int len) {
  (void)buffer;
  tcp_calls++;
  return len;
}

static void check_packet(uint8_t type, int len, int header_len, int broadcast) {
  int fd[2];
  struct device fake;
  uint8_t original[128], received[128], delivered[128], next[6], is_bcast = 9;
  const uint8_t hop[6] = {0x02, 1, 2, 3, 4, 5};
  const uint8_t originator[6] = {0x02, 6, 7, 8, 9, 10};
  memset(original, 0xa5, sizeof(original));
  memcpy(original, broadcast ? mac_all_one : hop, 6);
  memcpy(original + 6, hop, 6);
  original[12] = 0x43; original[13] = 0x05;
  original[14] = type; original[15] = 15; original[16] = 49;
  if (!broadcast) memcpy(original + 18, originator, 6);
  if (header_len) {
    // Encapsulated Ethernet ARP, with every byte otherwise left distinct.
    int inner = 14 + header_len;
    original[inner + 12] = 0x08; original[inner + 13] = 0x06;
  }
  assert(socketpair(AF_UNIX, SOCK_DGRAM, 0, fd) == 0);
  memset(&fake, 0, sizeof(fake));
  fake.tun_fd = fd[0]; dev = &fake; debug_tap = 0; tcp_calls = 0;
  assert(send(fd[1], original, len, 0) == len);
  assert(read_tap_dev(received, sizeof(received), next, &is_bcast) == len);
  assert(is_bcast == broadcast);
  assert(memcmp(next, broadcast ? mac_all_one : originator, 6) == 0);
  assert(memcmp(received, original, len) == 0);
  assert(write_tap_dev(received, len) == len);
  assert(recv(fd[1], delivered, sizeof(delivered), 0) == len);
  assert(memcmp(delivered, original, len) == 0);
  assert(tcp_calls == 0);  // Control traffic and ARP must not be TCP rewritten.
  close(fd[0]); close(fd[1]); dev = NULL;
}

int main(int argc, char **argv) {
  (void)argc; (void)argv;
  check_packet(0x00, 86, 0, 1);  // IV OGM discovery
  puts("PASS: OGM is broadcast and preserved on both TAP paths");
  check_packet(0x01, 70, 14, 1); // Broadcast-encapsulated ARP
  puts("PASS: BATMAN ARP broadcast is preserved on both TAP paths");
  check_packet(0x40, 66, 10, 0); // Unicast-encapsulated ARP
  puts("PASS: unicast uses destination originator and preserves ARP");
  check_packet(0x42, 74, 18, 0); // Four-address DAT ARP
  puts("PASS: four-address ARP is preserved");
  check_packet(0x44, 58, 0, 0);  // Unicast TVLV control traffic
  puts("PASS: TVLV control traffic is preserved");
  return 0;
}
