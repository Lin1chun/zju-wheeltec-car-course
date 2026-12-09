"""检查 CanMV K210 固件是否提供所需 image API（从 SDK 源码 py_image.c 中提取方法名）。

用法: python check_k210_api.py <py_image.c>
"""
import re
import sys

CAND = [
    'find_line_segments', 'find_lines', 'find_circles', 'find_rects',
    'find_template', 'resize', 'mean_pool', 'get_pixel', 'copy', 'binary',
    'erode', 'dilate', 'to_grayscale', 'lens_corr', 'rotation_corr',
    'find_blobs', 'find_qrcodes', 'find_apriltags', 'find_datamatrices',
    'find_barcodes', 'find_edges', 'find_hog', 'find_lbp', 'find_keypoints',
    'draw_string', 'draw_circle', 'draw_line', 'draw_rectangle', 'draw_cross',
    'draw_image', 'clear', 'save', 'load_image', 'compress', 'mask_ellipse',
    'mask_circle', 'mask_rectangle', 'midpoint_pool', 'integral',
]

s = open(sys.argv[1], encoding='utf-8', errors='replace').read()
found, missing = [], []
for name in CAND:
    if '"%s"' % name in s:
        found.append(name)
    else:
        missing.append(name)
print('FOUND  :', ', '.join(found))
print('MISSING:', ', '.join(missing))
# 固件传感器支持的 framesize
p2 = sys.argv[2] if len(sys.argv) > 2 else ''
if p2:
    t = open(p2, encoding='utf-8', errors='replace').read()
    for name in ['VGA', 'QVGA', 'QQVGA', 'HD', 'FHD', 'SVGA', 'XGA', 'UXGA']:
        i = t.find('sensor.%s' % name)
        print(name, 'FOUND' if i >= 0 else '-')
