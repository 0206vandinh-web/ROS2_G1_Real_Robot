import os
import numpy as np
import yaml

from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray

ROOT = Path("maps/live_3d")
SOURCE = ROOT / "g1_3d_20261215_165743.ply"

FLOOR = float(os.environ.get("FLOOR_Z", "0.0"))

CELL = 0.10
HEIGHT_CELL = 0.15
SURFACE_CELL = 0.18
WALL_TOL = 0.15
MIN_LENGTH = 0.8
MAX_PLANES = 24

rng = np.random.default_rng(42)

# 1. Read original map
with SOURCE.open("rb") as f:
    count = None

    while True:
        line = f.readline()

        if not line:
            raise RuntimeError("Invalid PLY header")

        if line.startswith(b"element vertex"):
            count = int(line.split()[-1])

        if line.strip() == b"end_header":
            break

    raw = np.fromfile(f,dtype="<f4").reshape(-1,3)

if count != len(raw):
    raise RuntimeError("PLY point count mismatch")

raw = raw[np.isfinite(raw).all(axis=1)]

print("ORIGINAL POINTS:",len(raw),flush=True)

# 2. Remove floor and ceiling candidates
p = raw[
    (raw[:,2] >= FLOOR+0.15) &
    (raw[:,2] <= FLOOR+2.60)
]

if len(p)<100:
    raise RuntimeError("Not enough points")

print("STRUCTURE INPUT POINTS:",len(p),flush=True)

# 3. Find vertically supported XY columns
keys = np.floor(
    p / np.array([CELL,CELL,HEIGHT_CELL])
).astype(np.int32)

keys = np.unique(keys,axis=0)

xy,idx,counts = np.unique(
    keys[:,:2],
    axis=0,
    return_inverse=True,
    return_counts=True
)

candidates = (xy[counts>=4]+0.5)*CELL

print("VERTICAL COLUMNS:",len(candidates),flush=True)

# 4. RANSAC horizontal line fitting
remaining = candidates.copy()

triangles = []
edges = []
segments = []

for plane in range(MAX_PLANES):

    if len(remaining)<12:
        break

    best_mask = None
    best_count = 0

    for _ in range(300):

        ids = rng.choice(
            len(remaining),2,replace=False
        )

        a,b = remaining[ids]
        u = b-a
        length = np.linalg.norm(u)

        if length<MIN_LENGTH:
            continue

        u = u/length
        n = np.array([-u[1],u[0]])

        distance = np.abs(
            (remaining[:,0]-a[0])*n[0] +
            (remaining[:,1]-a[1])*n[1]
        )

        mask = distance<WALL_TOL
        score = int(mask.sum())

        if score>best_count:
            best_count = score
            best_mask = mask

    if best_mask is None or best_count<12:
        break

    selected = remaining[best_mask]
    remaining = remaining[~best_mask]

    center = selected.mean(axis=0)

    _,_,vt = np.linalg.svd(
        selected-center,
        full_matrices=False
    )

    u = vt[0]
    n = np.array([-u[1],u[0]])

    along = np.sort(
        (selected-center)@u
    )

    # Do not connect large unsupported gaps
    groups = np.split(
        along,
        np.where(np.diff(along)>0.30)[0]+1
    )

    dxy = p[:,:2]-center

    normal_dist = np.abs(
        dxy[:,0]*n[0]+dxy[:,1]*n[1]
    )

    along_all = (
        dxy[:,0]*u[0]+dxy[:,1]*u[1]
    )

    for group in groups:

        if len(group)<8:
            continue

        lo,hi = float(group.min()),float(group.max())

        if hi-lo<MIN_LENGTH:
            continue

        mask = (
            (normal_dist<WALL_TOL) &
            (along_all>=lo) &
            (along_all<=hi)
        )

        support = p[mask]

        if len(support)<100:
            continue

        zlo,zhi = np.percentile(
            support[:,2],[5,95]
        )

        if zhi-zlo<0.60:
            continue

        # Build only locally supported surface cells
        uv = np.column_stack([
            along_all[mask],
            support[:,2]
        ])

        cells,cell_counts = np.unique(
            np.floor(uv/SURFACE_CELL).astype(int),
            axis=0,
            return_counts=True
        )

        occupied = {
            tuple(c)
            for c,k in zip(cells,cell_counts)
            if k>=3
        }

        if len(occupied)<12:
            continue

        def vertex(s,z):
            xy = center+u*s
            return (
                float(xy[0]),
                float(xy[1]),
                float(z)
            )

        for i,j in occupied:

            s0 = i*SURFACE_CELL
            s1 = (i+1)*SURFACE_CELL

            z0 = j*SURFACE_CELL
            z1 = (j+1)*SURFACE_CELL

            a = vertex(s0,z0)
            b = vertex(s1,z0)
            c = vertex(s1,z1)
            d = vertex(s0,z1)

            triangles.extend([
                a,b,c,a,c,d
            ])

            # Draw outer boundaries, not every grid edge
            if (i,j-1) not in occupied:
                edges.extend([a,b])

            if (i+1,j) not in occupied:
                edges.extend([b,c])

            if (i,j+1) not in occupied:
                edges.extend([c,d])

            if (i-1,j) not in occupied:
                edges.extend([d,a])

        segments.append({
            "length":float(hi-lo),
            "height":float(zhi-zlo),
            "support_points":int(len(support)),
            "surface_cells":int(len(occupied))
        })

        print(
            "STRUCTURE SEGMENT:",
            len(segments),
            "LENGTH:",round(hi-lo,2),
            "HEIGHT:",round(zhi-zlo,2),
            "SUPPORT:",len(support),
            flush=True
        )

print("STRUCTURE SEGMENTS:",len(segments),flush=True)
print("SURFACE TRIANGLES:",len(triangles)//3,flush=True)
print("OUTLINE EDGES:",len(edges)//2,flush=True)

(ROOT/"structure_report.yaml").write_text(
    yaml.safe_dump(segments,sort_keys=False)
)

if not segments:
    print(
        "WARNING: no supported wall segments found",
        flush=True
    )

# 5. Configure RViz
cfg = yaml.safe_load(
    (ROOT/"saved_map.rviz").read_text()
)

vm = cfg["Visualization Manager"]

vm["Global Options"]["Fixed Frame"] = "saved_map"
vm["Global Options"]["Background Color"] = "5; 8; 12"
vm["Global Options"]["Frame Rate"] = 30

def topic(name):
    return {
        "Value":name,
        "Reliability Policy":"Reliable",
        "Durability Policy":"Transient Local",
        "History Policy":"Keep Last",
        "Depth":1
    }

vm["Displays"] = [
    {
        "Class":"rviz_default_plugins/PointCloud2",
        "Name":"Environment Details",
        "Enabled":True,
        "Value":True,
        "Topic":topic("/structure/cloud"),
        "Style":"Points",
        "Size (Pixels)":1,
        "Alpha":0.20,
        "Color Transformer":"FlatColor",
        "Color":"100; 180; 210",
        "Position Transformer":"XYZ",
        "Decay Time":0
    },
    {
        "Class":"rviz_default_plugins/MarkerArray",
        "Name":"Transparent Wall Surfaces",
        "Enabled":True,
        "Value":True,
        "Topic":topic("/structure/surfaces")
    },
    {
        "Class":"rviz_default_plugins/MarkerArray",
        "Name":"White Wall Outlines",
        "Enabled":True,
        "Value":True,
        "Topic":topic("/structure/outlines")
    }
]

lo = np.percentile(p,2,axis=0)
hi = np.percentile(p,98,axis=0)
center = (lo+hi)/2

extent = max(hi[0]-lo[0],hi[1]-lo[1])

vm["Views"]["Current"] = {
    "Class":"rviz_default_plugins/Orbit",
    "Name":"Indoor Architecture View",
    "Distance":float(max(5,extent*1.3)),
    "Pitch":0.65,
    "Yaw":0.8,
    "Target Frame":"<Fixed Frame>",
    "Focal Point":{
        "X":float(center[0]),
        "Y":float(center[1]),
        "Z":float(center[2])
    }
}

# Remove robot control tools from offline viewer
vm["Tools"] = [
    {"Class":"rviz_default_plugins/Interact"},
    {"Class":"rviz_default_plugins/MoveCamera"},
    {"Class":"rviz_default_plugins/Select"},
    {"Class":"rviz_default_plugins/FocusCamera"}
]

(ROOT/"structure.rviz").write_text(
    yaml.safe_dump(cfg,sort_keys=False)
)

print("STRUCTURE RVIZ CONFIG: PASS",flush=True)

# 6. Publish offline structure model
rclpy.init()
node = Node("g1_structure_viewer")

qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

surface_pub = node.create_publisher(
    MarkerArray,"/structure/surfaces",qos
)

outline_pub = node.create_publisher(
    MarkerArray,"/structure/outlines",qos
)

cloud_pub = node.create_publisher(
    PointCloud2,"/structure/cloud",qos
)

def make_marker(name,kind,vertices,color,width=0.012):

    m = Marker()

    m.header.frame_id = "saved_map"

    m.ns = name
    m.id = 0

    m.type = kind
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0

    m.scale.x = width if kind==Marker.LINE_LIST else 1.0
    m.scale.y = 1.0
    m.scale.z = 1.0

    m.color.r,m.color.g,m.color.b,m.color.a = color

    m.points = [
        Point(x=float(x),y=float(y),z=float(z))
        for x,y,z in vertices
    ]

    return MarkerArray(markers=[m])

surfaces = make_marker(
    "wall_surfaces",
    Marker.TRIANGLE_LIST,
    triangles,
    (0.65,0.75,0.82,0.12)
)

outlines = make_marker(
    "wall_outlines",
    Marker.LINE_LIST,
    edges,
    (0.92,0.96,1.0,0.95)
)

details = p[::max(1,int(np.ceil(len(p)/100000)))]
details = np.ascontiguousarray(details,dtype="<f4")

cloud = PointCloud2()
cloud.header.frame_id = "saved_map"
cloud.height = 1
cloud.width = len(details)

cloud.fields = [
    PointField(
        name=n,
        offset=i*4,
        datatype=PointField.FLOAT32,
        count=1
    )
    for i,n in enumerate(("x","y","z"))
]

cloud.point_step = 12
cloud.row_step = len(details)*12
cloud.is_bigendian = False
cloud.is_dense = True
cloud.data = details.tobytes()

def publish_all():
    surface_pub.publish(surfaces)
    outline_pub.publish(outlines)
    cloud_pub.publish(cloud)

publish_all()

timer = node.create_timer(5.0,publish_all)

print("3D STRUCTURE VIEW: READY",flush=True)

try:
    rclpy.spin(node)

except (KeyboardInterrupt,ExternalShutdownException):
    pass

finally:
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
