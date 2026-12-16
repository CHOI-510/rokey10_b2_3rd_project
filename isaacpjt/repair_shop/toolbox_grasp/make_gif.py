"""OUT/frames/*.png → GIF (PIL). 사용: python make_gif.py <run_dir> [ms_per_frame] [width]"""
import sys
from pathlib import Path

from PIL import Image

run = Path(sys.argv[1])
ms = int(sys.argv[2]) if len(sys.argv) > 2 else 80
width = int(sys.argv[3]) if len(sys.argv) > 3 else 560
files = sorted((run / 'frames').glob('f*.png'))
frames = []
for f in files:
    im = Image.open(f).convert('RGB')
    im = im.resize((width, int(im.height * width / im.width)), Image.LANCZOS)
    frames.append(im.quantize(colors=128, method=Image.MEDIANCUT, dither=Image.NONE))
frames[0].save(run / f'{run.name}.gif', save_all=True, append_images=frames[1:], duration=ms, loop=0, optimize=True)
print(len(frames), 'frames ->', run / f'{run.name}.gif')
