"""从 CanMV K210 SDK 的 apriltag.c 中提取 tag36h11 码本，生成 apriltag_codes.py。

用法（Windows, DSH 自带 Python）:
    python extract_apriltag_codes.py <apriltag.c 路径> <输出目录>

apriltag.c 来源：local/k210/images-and-sdk/SDK/k210-canmv.tar.gz 内
components/micropython/port/src/omv/img/apriltag.c
"""
import re
import sys
import os


def extract(src_path):
    text = open(src_path, encoding='utf-8', errors='replace').read()
    m = re.search(r'const apriltag_family_t tag36h11\s*=\s*\{(.*?)\n\};', text, re.S)
    if not m:
        raise SystemExit('未找到 tag36h11 定义')
    body = m.group(1)
    codes = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]+)UL', body)]
    if len(codes) != 587:
        raise SystemExit('码字数异常: %d' % len(codes))
    if len(set(codes)) != 587:
        raise SystemExit('码字有重复')
    return codes


def write_module(codes, out_dir):
    path = os.path.join(out_dir, 'apriltag_codes.py')
    lines = [
        '"""AprilTag 36h11 码本（从 CanMV K210 SDK 的 apriltag.c 提取）。',
        '',
        '来源：local/k210/images-and-sdk/SDK/k210-canmv.tar.gz 内',
        'components/micropython/port/src/omv/img/apriltag.c（AprilTag 库，BSD-2-Clause）。',
        '仅提取 tag36h11 家族的 587 条 36-bit 码字，供 PC 端原型解码校验使用；',
        'K210 板端直接调用 image.find_apriltags()，不需要本文件。',
        '',
        '本文件由 extract_apriltag_codes.py 生成，不要手改。',
        '"""',
        '',
        'TAG36H11_CODES = [',
    ]
    for i in range(0, len(codes), 6):
        chunk = ', '.join('0x%09x' % c for c in codes[i:i + 6])
        lines.append('    ' + chunk + ',')
    lines.append(']')
    lines.append('')
    lines.append('TAG36H11_D = 6      # 数据区 6x6 bit')
    lines.append('TAG36H11_BORDER = 1 # 黑边 1 bit')
    lines.append('TAG36H11_H = 11     # 最小汉明距离')
    lines.append('')
    open(path, 'w', encoding='utf-8', newline='\n').write('\n'.join(lines))
    return path


if __name__ == '__main__':
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
    codes = extract(src)
    print('提取 %d 条 tag36h11 码字' % len(codes))
    print('写入', write_module(codes, out))
