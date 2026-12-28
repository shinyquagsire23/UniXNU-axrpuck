# Local copies of files on raw.githubusercontent.com (tmp/github-cache, named by the SHA-256 of the address); the build checks each one's hash again.
import hashlib, io, pathlib, urllib.request
_open = urllib.request.urlopen
def urlopen(request, *a, **k):
    url = request.full_url if isinstance(request, urllib.request.Request) else request
    p = pathlib.Path(__file__).resolve().parents[3] / 'tmp/github-cache' / hashlib.sha256(url.encode()).hexdigest()
    return io.BytesIO(p.read_bytes()) if p.exists() else _open(request, *a, **k)
urllib.request.urlopen = urlopen
