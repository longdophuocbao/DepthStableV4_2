from pathlib import Path
import re, json,struct
root=Path(__file__).resolve().parents[1]
base=root.parent/'DepthStableV4_3'
def text(d,n):return (d/'src'/n).read_text(encoding='utf8')
def logic(d):
    return re.sub(r'#if USB_EXPERIMENT\n.*?#endif\n','',text(d,'controller.cpp'),flags=re.S).split()
assert logic(base)==logic(root)
for name in ['model.h','model.cpp','filters.h','controller.h']:
    assert text(root,name)==text(base,name)
for path in (root/'src').glob('*'):
    assert not re.search(r'Serial2|USE_SERIAL2_PANEL|panelAllowed|GateWifiButton',path.read_text('utf8')),path
schema=json.loads((root/'simulate/schema.json').read_text())
assert struct.calcsize(schema['fmt'])==688 and len(schema['keys'])==171
print('PASS: firmware controller outside USB instrumentation, model, filters, no panel UART, layout')
