"""Trial-only mapped corridor around HOME; the moving gate is absent from this map."""
from pathlib import Path
from xml.etree import ElementTree as ET
from PIL import Image, ImageDraw
import yaml


def prepare(world, source):
    config = yaml.safe_load(source.read_text())
    original = Image.open(source.parent / config['image'])
    paint = ImageDraw.Draw(original)
    tree = ET.parse(world)
    for name, x, y, width, depth in [('left', 1., .85, 5., .12), ('right', 1., -.85, 5., .12),
                                     ('end', 3.45, 0., .12, 1.8), ('start', -1.45, 0., .12, 1.8)]:
        geom = f'<geometry><box><size>{width} {depth} 0.7</size></box></geometry>'
        element = ET.fromstring(f'<model name="trial_{name}"><static>true</static>'
                                f'<pose>{x} {y} 0.35 0 0 0</pose><link name="wall">'
                                f'<collision name="solid">{geom}</collision>'
                                f'<visual name="face">{geom}</visual></link></model>')
        tree.find('world').append(element)
        ox, oy, _ = config['origin']
        res = config['resolution']
        def pixel(px, py):
            return int((px-ox)/res), original.height-1-int((py-oy)/res)
        paint.rectangle([pixel(x-width/2,y+depth/2), pixel(x+width/2,y-depth/2)], fill=0)
    tree.write(world)
    dest = Path(world).with_suffix('.yaml')
    original.save(dest.with_suffix('.pgm'))
    config['image'] = dest.with_suffix('.pgm').name
    dest.write_text(yaml.safe_dump(config))
    return dest
