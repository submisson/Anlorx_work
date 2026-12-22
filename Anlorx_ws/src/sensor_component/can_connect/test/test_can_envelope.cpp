#include "../src/can_envelope.hpp"

int main()
{
  using namespace gateway;
  Frame frame{0x29a, false, {1,2,3,4,5,6,7,8}};
  Packet packet{8,0,0,2,0x9a,1,2,3,4,5,6,7,8};
  if (pack(frame) != packet) return 1;
  Frame out;
  if (!unpack(packet, out) || out.id != 0x29a || out.extended || out.data != frame.data) return 2;
  packet[0] = 7;
  if (unpack(packet, out)) return 3;
  packet[0] = 8;
  packet[1] = 0x11;
  if (unpack(packet, out)) return 4;
  packet[0] = 0x88;
  if (!unpack(packet, out) || !out.extended || out.id != 0x1100029a || pack(out) != packet) return 5;
  return 0;
}
