import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import keys as k  # noqa: E402
assert k.steps(['tab', 'shift+tab', 'text:aB 1!+', 'hold:500:down', 'wait:5', '=']) == [
    (43, 0, 60), (43, 2, 60), (4, 0, 40), (5, 2, 40), (44, 0, 40), (30, 0, 40), (30, 2, 40), (46, 2, 40), (81, 0, 500), (0, 0, 5), (46, 0, 60)]
for bad in ('foo', 'text:é', 'super+a', 'shift+'):
    try:
        k.steps([bad])
    except ValueError:
        continue
    raise SystemExit(f'{bad} was taken')
sent = []
k.press(lambda *a: (sent.append(a), 'busy' if len(sent) < 3 else 'queued')[1], 43, 0, 60)
assert sent == [(43, 0, 9)] * 3, sent
print('keys: ok')
