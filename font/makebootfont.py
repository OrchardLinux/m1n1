#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The boot picker's font: the letters it can show, and the Apple logo as U+F8FF.

  uv run --with fonttools font/makebootfont.py SourceCodePro-Medium.ttf font/bootpicker.ttf

Hinting, layout tables and every other glyph are dropped. The Open Font License
reserves the original's name, so the result has a name of its own.
"""
import re
import sys

from fontTools import subset
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.transformPen import TransformPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.svgLib.path import parse_path
from fontTools.ttLib import TTFont

APPLE = 0xF8FF
# 24 units high, as drawn in the boot picker's design
APPLE_PATH = (
    'M12.152 6.896c-0.948 0-2.415-1.078-3.96-1.04-2.04 0.027-3.91 1.183-4.961 3.014'
    '-2.117 3.675-0.546 9.103 1.519 12.09 1.013 1.454 2.208 3.09 3.792 3.039 1.52-0.065'
    ' 2.09-0.987 3.935-0.987 1.831 0 2.35 0.987 3.96 0.948 1.637-0.026 2.676-1.48 3.676'
    '-2.948 1.156-1.688 1.636-3.325 1.662-3.415-0.039-0.013-3.182-1.221-3.22-4.857'
    '-0.026-3.04 2.48-4.494 2.597-4.559-1.429-2.09-3.623-2.324-4.39-2.376-2-0.156-3.675'
    ' 1.09-4.61 1.09z m3.378-3.066c0.843-1.012 1.4-2.427 1.245-3.83-1.207 0.052-2.662'
    ' 0.805-3.532 1.818-0.78 0.896-1.454 2.338-1.273 3.714 1.338 0.104 2.715-0.688 3.559'
    '-1.701z')


def main():
    source, output = sys.argv[1:]
    font = TTFont(source)
    options = subset.Options()
    options.hinting = False
    options.layout_features = []
    options.name_IDs = []
    options.notdef_outline = True
    options.drop_tables += ['GPOS', 'GSUB', 'GDEF', 'BASE', 'DSIG', 'STAT', 'meta']
    letters = [*range(0x20, 0x7f), *range(0xa0, 0x180), 0x2013, 0x2014, 0x2019, 0x2026]
    cutter = subset.Subsetter(options)
    cutter.populate(unicodes=letters)
    cutter.subset(font)

    # One em high, so the logo drawn at N pixels per em is N pixels high.
    em = font['head'].unitsPerEm
    scale = em / 24
    pen = TTGlyphPen(None)
    parse_path(APPLE_PATH, TransformPen(Cu2QuPen(pen, em / 1000), (scale, 0, 0, -scale, 0, em)))
    font.setGlyphOrder(font.getGlyphOrder() + ['apple'])
    font['glyf']['apple'] = pen.glyph()
    font['hmtx']['apple'] = (em, 0)
    for table in font['cmap'].tables:
        if table.isUnicode():
            table.cmap[APPLE] = 'apple'
    for record, text in ((1, 'm1n1 Boot Picker'), (2, 'Regular'), (4, 'm1n1 Boot Picker'),
                         (6, 'm1n1BootPicker'),
                         (13, 'SIL Open Font License 1.1, https://openfontlicense.org')):
        font['name'].setName(text, record, 3, 1, 0x409)
    font.save(output)


if __name__ == '__main__':
    main()
