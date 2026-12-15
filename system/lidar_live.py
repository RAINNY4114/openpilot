import sys, time
sys.path.insert(0, "/data/openpilot")
import openpilot.cereal.messaging as messaging

sm = messaging.SubMaster(['amapNavi'])
n_ok = 0
last = None
t0 = time.time()
for i in range(60):
    sm.update(100)
    if sm.updated['amapNavi']:
        n = sm['amapNavi']
        n_ok += 1
        cur = (int(n.leftBlind), int(n.rightBlind))
        if cur != last:
            print("t=%.2f  leftBlind=%d (bits L0=%d L2=%d L3=%d)  rightBlind=%d (R0=%d R2=%d R3=%d)  navValid=%s"
                  % (time.time() - t0, cur[0], cur[0] & 1, (cur[0] >> 2) & 1, (cur[0] >> 3) & 1,
                     cur[1], cur[1] & 1, (cur[1] >> 2) & 1, (cur[1] >> 3) & 1, bool(n.navValid)))
            last = cur
    time.sleep(0.05)

print("-" * 60)
print("elapsed_s      :", round(time.time() - t0, 2))
print("amapNavi recvd :", n_ok)
print("seen           :", sm.seen['amapNavi'])
print("valid          :", sm.valid['amapNavi'])
print("freq_est_hz    :", round(n_ok / max(time.time() - t0, 0.01), 1))
if last:
    print("final L/R      :", last)
