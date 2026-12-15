import socket, struct, time, collections, sys

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
PORT = 4211

try:
    s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0003))
except PermissionError:
    print("PERM_DENIED: need CAP_NET_RAW")
    sys.exit(2)

s.bind(("wlan0", 0))
s.settimeout(1.0)

src = collections.Counter()
pkt_show = []
t0 = time.time()
n_total = 0
n_4211 = 0

while time.time() - t0 < DUR:
    try:
        frame, addr = s.recvfrom(65535)
    except socket.timeout:
        continue
    n_total += 1
    if len(frame) < 34:
        continue
    eth_proto = struct.unpack("!H", frame[12:14])[0]
    off = 14
    if eth_proto == 0x8100:
        eth_proto = struct.unpack("!H", frame[16:18])[0]
        off = 18
    if eth_proto != 0x0800:
        continue
    ip = frame[off:]
    if len(ip) < 20:
        continue
    ihl = (ip[0] & 0x0F) * 4
    proto = ip[9]
    if proto != 17:
        continue
    sip = socket.inet_ntoa(ip[12:16])
    dip = socket.inet_ntoa(ip[16:20])
    udp = ip[ihl:]
    if len(udp) < 8:
        continue
    sport, dport, ulen = struct.unpack("!HHH", udp[:6])
    if dport != PORT and sport != PORT:
        continue
    n_4211 += 1
    src[(sip, sport, dip, dport)] += 1
    if len(pkt_show) < 4:
        payload = udp[8:]
        pkt_show.append((sip, sport, dip, dport, len(payload), payload[:200]))

print("=" * 66)
print("capture_s        :", round(time.time() - t0, 1))
print("frames_total     :", n_total)
print("frames_udp_4211  :", n_4211)
print("-" * 66)
if src:
    for k, v in src.most_common(10):
        print("  %s:%d -> %s:%d   %d pkts" % (k[0], k[1], k[2], k[3], v))
else:
    print("  (no UDP traffic touching port 4211)")
print("-" * 66)
for sip, sport, dip, dport, plen, pay in pkt_show:
    print("sample %s:%d -> %s:%d len=%d" % (sip, sport, dip, dport, plen))
    try:
        print("  ", pay.decode("utf-8", "replace")[:190])
    except Exception:
        print("  <binary>")
