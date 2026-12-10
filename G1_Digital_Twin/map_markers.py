"""Conservative occupancy grid aggregation for shader-independent visualization only."""
import math

def blocks(g,max_blocks=16000):
    w,h,r=int(g['width']),int(g['height']),float(g['resolution']);data=g['data'];o=g['origin']
    if not 0<w*h<=4000000 or len(data)!=w*h or not math.isfinite(r) or r<=0 or len(o)!=7 or not all(map(math.isfinite,o)) or abs(sum(x*x for x in o[3:])-1)>.01:raise ValueError('invalid grid')
    stride=max(1,math.ceil(.15/r),math.ceil(math.sqrt(w*h/max_blocks)))
    while math.ceil(w/stride)*math.ceil(h/stride)>max_blocks:stride+=1
    free=[];occ=[]
    for y in range(0,h,stride):
        for x in range(0,w,stride):
            vals=[data[i*w+j] for i in range(y,min(y+stride,h)) for j in range(x,min(x+stride,w))]
            center=((x+stride*.5)*r,(y+stride*.5)*r,0.)
            if any(v>=65 for v in vals):occ.append(center)
            elif len(vals)==stride*stride and all(v==0 for v in vals):free.append(center)
    return stride*r,free,occ

def markers(g,stamp):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker,MarkerArray
    reset=Marker();reset.action=Marker.DELETEALL;reset.header.frame_id='map';reset.header.stamp=stamp
    out=[reset]
    if g:
        size,free,occ=blocks(g);o=g['origin']
        for i,(pts,c,z) in enumerate([(free,(.78,.82,.85,1.),-.035),(occ,(.15,.19,.23,1.),.015)]):
            if not pts:continue
            m=Marker();m.header.frame_id='map';m.header.stamp=stamp;m.ns='grid';m.id=i;m.type=Marker.CUBE_LIST;m.action=Marker.ADD
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,o[:3]);m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=map(float,o[3:]);m.scale.x=m.scale.y=float(size);m.scale.z=.025;m.color.r,m.color.g,m.color.b,m.color.a=c;m.points=[Point(x=float(x),y=float(y),z=z) for x,y,_ in pts];out.append(m)
    return MarkerArray(markers=out)
