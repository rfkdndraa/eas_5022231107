import os, rosbag
b = rosbag.Bag(os.path.expanduser('~/eas_bags/mission.bag'))
names = {2: 'PREEMPTED', 3: 'SUCCEEDED', 4: 'ABORTED', 5: 'REJECTED', 6: 'PREEMPTING', 7: 'RECALLING', 8: 'RECALLED', 9: 'LOST'}
t0 = b.get_start_time()
ev = []
for topic, m, t in b.read_messages(topics=['/move_base/current_goal', '/move_base/result']):
    if topic == '/move_base/current_goal':
        p = m.pose.position
        ev.append((t.to_sec(), 'goal   (%.2f, %.2f)' % (p.x, p.y)))
    else:
        s = m.status.status
        ev.append((t.to_sec(), 'hasil  %s' % names.get(s, s)))
for ts, txt in ev:
    print('t=%6.1f s  %s' % (ts - t0, txt))
first = [e for e in ev if e[1].startswith('goal')][0][0]
print('durasi misi (goal pertama -> hasil terakhir): %.0f s = %.1f menit' % (ev[-1][0] - first, (ev[-1][0] - first) / 60))
b.close()
