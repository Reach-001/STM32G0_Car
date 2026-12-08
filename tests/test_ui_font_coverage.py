"""核对三种字号的实际映射，包含全角标点，避免新增文案显示缺字方框。"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]

TOKEN_RE = re.compile(
    r'//[^\n]*|/\*.*?\*/|\'(?:\\.|[^\'\\])*\'|("(?:\\.|[^"\\])*")',
    re.S,
)


class FontCoverage(unittest.TestCase):
    def test_all_screen_strings(self):
        required = set('？。，')
        for name in ('app_ui.c', 'app_uart_stm32.c', 'app_web_server.c', 'app_ble_bridge.c'):
            source = (ROOT / 'ESP32_UI/main' / name).read_text()
            for m in TOKEN_RE.finditer(source):
                lit = m.group(1)
                if not lit:
                    continue
                required.update(
                    c for c in lit
                    if ord(c) > 127 and not c.isspace() and not (0xE000 <= ord(c) <= 0xF8FF)
                )
        source = (ROOT / 'ESP32_UI/main/ui_font_cn.c').read_text()
        for size in (12, 14, 16):
            with self.subTest(size=size):
                cmap = re.search(rf'ui_font_cn_{size}_cmaps\[\].*?range_start = (\d+)', source, re.S)
                offsets = re.search(rf'ui_font_cn_{size}_unicode_list\[\] = \{{(.*?)\}}', source, re.S)
                self.assertIsNotNone(cmap)
                self.assertIsNotNone(offsets)
                start = int(cmap.group(1))
                mapped = {chr(start + int(n, 16)) for n in re.findall(r'0x([0-9A-Fa-f]+)', offsets.group(1))}
                self.assertFalse(required - mapped, f'{size}px missing: {sorted(required - mapped)}')

if __name__ == '__main__':
    unittest.main()
