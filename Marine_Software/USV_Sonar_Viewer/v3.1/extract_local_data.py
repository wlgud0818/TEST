from pathlib import Path
import json, sys
if len(sys.argv) != 2:
    raise SystemExit('Usage: python extract_local_data.py ORIGINAL_V3_1.html')
s = Path(sys.argv[1]).read_text(encoding='utf-8-sig')
a = s.index('<script>const D=') + len('<script>const D=')
_, n = json.JSONDecoder().raw_decode(s[a:])
p = Path(__file__).with_name('data.local.js')
p.write_text('const D=' + s[a:a+n] + ';\n', encoding='utf-8')
print('Local data saved (do not commit):', p)
