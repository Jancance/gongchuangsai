"""Shared by Orange Pi and desktop. Cell IDs, not screen row numbers, are on the wire."""
from binascii import crc_hqx
from heapq import heappush, heappop
YELLOW={6,8,16,18}
# Inner lanes between the four yellow cells, including their intersection.
CROSS={7,11,12,13,17}
def xy(i):
    r,c=divmod(i,5)
    return (4-c if r%2 else c,r)
def cell(x,y):
    if not (0<=x<2400 and 0<=y<2400): raise ValueError("地图范围错误")
    r,c=int(y//480),int(x//480)
    return 5*r+(4-c if r%2 else c)
def packet(*args):
    b=(','.join(map(str,args))+',').encode('ascii')
    return b+('%04X\r\n'%crc_hqx(b,65535)).encode()
def unpack(line):
    data,crc=line.rstrip(b'\r\n').rsplit(b',',1)
    if len(crc)!=4 or int(crc,16)!=crc_hqx(data+b',',65535):raise ValueError("CRC")
    return data.decode('ascii').split(',')
def search(start,goal,blocked):
    blocked=set(blocked)|YELLOW
    if start in blocked or goal in blocked:raise ValueError('起点或目标被占用')
    gx,gy=xy(goal)
    # Lexicographic A*: grid distance, visits to the cross, then turns.
    zero=(0,0,0)
    q=[(zero,start,4,zero,[start])]
    costs={(start,4):zero}
    while q:
        _,i,d,cost,path=heappop(q)
        if i==goal:return path
        if costs[i,d]!=cost:continue
        x,y=xy(i)
        for k,(dx,dy) in enumerate(((1,0),(0,1),(-1,0),(0,-1))):
            u,v=x+dx,y+dy
            if not (0<=u<5 and 0<=v<5):continue
            j=v*5+(4-u if v%2 else u)
            g=(cost[0]+1,cost[1]+int(j in CROSS),cost[2]+int(d!=4 and k!=d))
            if j in blocked or ((j,k) in costs and costs[j,k]<=g):continue
            costs[j,k]=g
            priority=(g[0]+abs(u-gx)+abs(v-gy),g[1],g[2])
            heappush(q,(priority,j,k,g,path+[j]))
    raise ValueError('无可行路线')
def legs(zone,blocked):
    if zone not in (1,2): raise ValueError('起点错误')
    z=4 if zone==1 else 0
    ids=[z,2,14,10,22,14,10,22,z]
    return [search(a,b,blocked) for a,b in zip(ids,ids[1:])]
def reply(line):
    kind,*fields=unpack(line)
    version,zone,layout,mask=map(int,fields)
    if kind!='~Q9' or not version or not layout or mask>>25:raise ValueError('地图错误')
    try:
        paths=legs(zone,[i for i in range(25) if mask>>i&1])
        data='.'.join(''.join(chr(65+i) for i in p) for p in paths)
    except ValueError:data='!'
    return packet('~P9',version,zone,layout,mask,data)
