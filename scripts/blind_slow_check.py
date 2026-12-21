#!/usr/bin/env python3
"""--blind-slow along a 1.4 m corridor with doorways on both sides (or
--open: an empty room; --pillar: with a 0.8 m pillar 1 m off the way):
prints the speed nav_brain plans at, at each point.

    cargo build --release --features "navigation perception" --example nav_brain
    python3 scripts/blind_slow_check.py target/release/examples/nav_brain
"""
import json, math, subprocess, sys
res=0.1; W,H=140,80
grid=[[0]*W for _ in range(H)]
def box(x0,y0,x1,y1):
    for j in range(int(round(y0/res)),int(round(y1/res))):
        for i in range(int(round(x0/res)),int(round(x1/res))):
            if 0<=i<W and 0<=j<H: grid[j][i]=100
box(0,0,14,0.1); box(0,7.9,14,8); box(0,0,0.1,8); box(13.9,0,14,8)
# corridor y 3.3..4.7 with doorways at x 5.05-5.95 and 9.05-9.95 on both sides
for y0,y1 in [(3.2,3.3),(4.7,4.8)]:
    box(0,y0,5.05,y1); box(5.95,y0,9.05,y1); box(9.95,y0,14,y1)
if '--open' in sys.argv:  # an open room: no corridor
    grid=[[0]*W for _ in range(H)]; box(0,0,14,0.1); box(0,7.9,14,8); box(0,0,0.1,8); box(13.9,0,14,8)
if '--pillar' in sys.argv: box(6.5,5.0,7.3,5.8)
def occ(x,y):
    i,j=int(x/res),int(y/res); return not(0<=i<W and 0<=j<H) or grid[j][i]>=50
def scan(x,y):
    rs=[]
    for k in range(360):
        a=-math.pi+2*math.pi*k/360; d=0.0
        while d<10 and not occ(x+d*math.cos(a),y+d*math.sin(a)): d+=0.02
        rs.append(round(d,3))
    return rs
p=subprocess.Popen([sys.argv[1],'--blind-slow','--radius','0.3','--cell','0.1'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
def send(o): p.stdin.write(json.dumps(o)+'\n'); p.stdin.flush()
send({"map":{"resolution":res,"origin":[0,0],"width":W,"height":H,"data":[v for row in grid for v in row]}})
send({"goal":[13.0,4.0]})
for t,x in enumerate([1.0,2.5,3.5,4.2,4.8,5.5,6.2,7.0,8.0,8.8,9.5,10.5,11.5,12.5]):
    send({"t":t*0.5,"x":x,"y":4.0,"yaw":0.0,"vx":0,"vy":0,"angle_min":-math.pi,"angle_increment":2*math.pi/360,"range_max":10,"ranges":scan(x,4.0),"plan":True})
    r=json.loads(p.stdout.readline())
    print(f"x={x:4.1f} blind_cap={r.get('blind_cap')} plan_pts={len(r.get('plan',[]))} {r.get('plan_error','')}")
p.stdin.close(); p.wait()
