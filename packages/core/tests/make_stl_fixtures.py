"""
Run once to generate binary STL fixtures for MESH tests.
  python make_stl_fixtures.py
"""
import struct
import math
import os

OUT = os.path.join(os.path.dirname(__file__), "fixtures")

def write_binary_stl(path, triangles):
    """triangles: list of (normal, v0, v1, v2) each a (3,) tuple of floats."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as f:
        f.write(b'\x00' * 80)          # header
        f.write(struct.pack('<I', len(triangles)))
        for normal, v0, v1, v2 in triangles:
            f.write(struct.pack('<3f', *normal))
            f.write(struct.pack('<3f', *v0))
            f.write(struct.pack('<3f', *v1))
            f.write(struct.pack('<3f', *v2))
            f.write(struct.pack('<H', 0))   # attribute

def cube_triangles(size=0.1):
    """12 triangles making a convex unit cube."""
    s = size / 2
    verts = [
        (-s,-s,-s),(s,-s,-s),(s,s,-s),(-s,s,-s),
        (-s,-s, s),(s,-s, s),(s,s, s),(-s,s, s),
    ]
    faces = [
        (0,1,2),(0,2,3),  # -Z
        (4,6,5),(4,7,6),  # +Z
        (0,4,5),(0,5,1),  # -Y
        (2,6,7),(2,7,3),  # +Y
        (0,3,7),(0,7,4),  # -X
        (1,5,6),(1,6,2),  # +X
    ]
    normals = [
        (0,0,-1),(0,0,-1),
        (0,0,1),(0,0,1),
        (0,-1,0),(0,-1,0),
        (0,1,0),(0,1,0),
        (-1,0,0),(-1,0,0),
        (1,0,0),(1,0,0),
    ]
    return [(normals[i], verts[faces[i][0]], verts[faces[i][1]], verts[faces[i][2]])
            for i in range(len(faces))]

def sphere_triangles(r=0.05, lat_steps=16, lon_steps=16):
    """Icosphere-like sphere via lat/lon grid — non-convex in terms of test (~512 faces)."""
    tris = []
    for i in range(lat_steps):
        theta0 = math.pi * i / lat_steps
        theta1 = math.pi * (i+1) / lat_steps
        for j in range(lon_steps):
            phi0 = 2*math.pi * j / lon_steps
            phi1 = 2*math.pi * (j+1) / lon_steps
            def v(t, p):
                return (r*math.sin(t)*math.cos(p), r*math.sin(t)*math.sin(p), r*math.cos(t))
            v00, v01 = v(theta0,phi0), v(theta0,phi1)
            v10, v11 = v(theta1,phi0), v(theta1,phi1)
            def n(a,b,c):
                ax,ay,az = b[0]-a[0],b[1]-a[1],b[2]-a[2]
                bx,by,bz = c[0]-a[0],c[1]-a[1],c[2]-a[2]
                nx,ny,nz = ay*bz-az*by, az*bx-ax*bz, ax*by-ay*bx
                l = (nx*nx+ny*ny+nz*nz)**0.5 or 1
                return (nx/l,ny/l,nz/l)
            tris.append((n(v00,v10,v11), v00, v10, v11))
            tris.append((n(v00,v11,v01), v00, v11, v01))
    return tris

if __name__ == '__main__':
    # convex_box.stl — 12 faces, valid convex binary STL
    write_binary_stl(
        os.path.join(OUT, "meshes", "convex_box.stl"),
        cube_triangles(0.1),
    )
    # highface_sphere.stl — ~512 faces (> 1000 trigger needs bigger grid)
    sphere_tris = sphere_triangles(0.05, lat_steps=18, lon_steps=36)
    write_binary_stl(
        os.path.join(OUT, "meshes", "sphere_512.stl"),
        sphere_tris,
    )
    # highface collision — >1000 faces
    big_sphere = sphere_triangles(0.05, lat_steps=26, lon_steps=40)
    write_binary_stl(
        os.path.join(OUT, "meshes", "highface_1040.stl"),
        big_sphere,
    )
    print(f"sphere_512: {len(sphere_tris)} faces")
    print(f"highface_1040: {len(big_sphere)} faces")
    print("Done.")
