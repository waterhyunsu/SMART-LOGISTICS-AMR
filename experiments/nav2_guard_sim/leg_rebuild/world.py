"""합성 방 (실측 지도 아님). 비대칭 구조물로 AMCL이 한 자세로 모이게 한다."""
def box(x0, y0, x1, y1): return [(x0,y0,x1,y0),(x1,y0,x1,y1),(x1,y1,x0,y1),(x0,y1,x0,y0)]
BOXES = [(-2., 1.1, -1.3, 1.8), (1.6, -1.8, 2.4, -1.2), (.3, 1.5, .8, 1.8)]
ROOM = (-2., -1.8, 2.4, 1.8)
SEGS = box(*ROOM) + [s for b in BOXES for s in box(*b)]
def write(folder, res=.05):
    ox, oy, w, h = -2.5, -2.3, 108, 92
    img = bytearray()
    for r in range(h-1, -1, -1):
        for c in range(w):
            x, y = ox+(c+.5)*res, oy+(r+.5)*res
            inside = ROOM[0] < x < ROOM[2] and ROOM[1] < y < ROOM[3]
            solid = any(a <= x <= c1 and b <= y <= d for a, b, c1, d in BOXES)
            near = ROOM[0]-res < x < ROOM[2]+res and ROOM[1]-res < y < ROOM[3]+res
            img.append(254 if inside and not solid else 0 if near else 205)
    open(folder+'/map.pgm', 'wb').write(b'P5\n%d %d\n255\n' % (w, h)+bytes(img))
    open(folder+'/map.yaml', 'w').write(f'image: map.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox}, {oy}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
