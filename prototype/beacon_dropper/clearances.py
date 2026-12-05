import dropper as D
body, pusher, bridge = D.make_body(), D.make_pusher(), D.make_bridge()
T = D.ZF + D.TAB_Z
servo = D.box(D.HUB_U - 17.1, D.HUB_U + 6.5, -6.1, 6.1, T - 4.1, T + 18.7).union(D.box(D.HUB_U - 22.5, D.HUB_U + 11.0, -6.1, 6.1, T, T + 2.5)).union(D.cyl(D.HUB_U, 0, T - 8.7, T - 4.0, 11.8))
pod = D.make_pod_assembled()
def dist(a, b): return round(a.val().distance(b.val()), 2)
print('angle  crank-body crank-bridge crank-pusher crank-servo pusher-bridge  pod2-crank')
for ang in (0, 45, 90, 135, 180):
    sh = D.pusher_shift(ang); c = D.crank_at(ang); p = pusher.translate((sh, 0, 0))
    pod2 = pod.translate((D.PU / 2 + 0.5, 0, D.ZF + D.PH))
    print(f'{ang:5d}  {dist(c, body):10} {dist(c, bridge):12} {dist(c, p):12} {dist(c, servo):11} {dist(p, bridge):13} {dist(c, pod2):10}')
# pusher vs body excluding the floor contact: raise the pusher 0.01 and measure
for ang in (0, 90, 180):
    sh = D.pusher_shift(ang); p = pusher.translate((sh, 0, 0.05))
    print('pusher-body (lifted 0.05)', ang, dist(p, body))
# pusher lift allowed by the gibs: move up until contact
import cadquery as cq
p = pusher
for dz in [x * 0.1 for x in range(1, 40)]:
    v = p.translate((0, 0, dz)).intersect(body).val().Volume()
    if v > 0.01: print('pusher can lift', round(dz - 0.1, 1), 'mm before the gibs hold it'); break
# lateral play
for dy in [x * 0.05 for x in range(1, 40)]:
    v = p.translate((0, dy, 0.05)).intersect(body).val().Volume()
    if v > 0.01: print('pusher lateral play', round(dy - 0.05, 2), 'mm'); break
