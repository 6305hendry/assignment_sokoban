"""Inspect the sandboxed preview over a local Chrome debugging connection."""
import base64
import json
from pathlib import Path
import secrets
import socket
import struct
import subprocess
import time
import urllib.request

ROOT = Path(__file__).resolve().parent

class CDP:
    def __init__(self, url):
        from urllib.parse import urlsplit
        u = urlsplit(url)
        self.sock = socket.create_connection((u.hostname, u.port), timeout=180)
        key = base64.b64encode(secrets.token_bytes(16)).decode()
        self.sock.sendall((f"GET {u.path} HTTP/1.1\r\nHost: {u.hostname}:{u.port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        header = b""
        while not header.endswith(b"\r\n\r\n"):
            header += self.sock.recv(1)
        if b"101" not in header.split(b"\r\n")[0]:
            raise RuntimeError(header)
        self.counter = 0
        self.events = []

    def read(self, n):
        out = b""
        while len(out) < n:
            chunk = self.sock.recv(n-len(out))
            if not chunk:
                raise RuntimeError("Browser socket closed")
            out += chunk
        return out

    def receive(self):
        first, second = self.read(2)
        length = second & 127
        if length == 126:
            length = struct.unpack("!H", self.read(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", self.read(8))[0]
        mask = self.read(4) if second & 128 else None
        payload = self.read(length)
        if mask:
            payload = bytes(v ^ mask[i % 4] for i,v in enumerate(payload))
        return json.loads(payload)

    def call(self, method, params=None):
        self.counter += 1
        request = json.dumps({"id":self.counter,"method":method,"params":params or {}}).encode()
        mask = secrets.token_bytes(4)
        n = len(request)
        header = bytes([129,128|n]) if n<126 else bytes([129,254])+struct.pack("!H",n)
        self.sock.sendall(header+mask+bytes(v ^ mask[i%4] for i,v in enumerate(request)))
        while True:
            answer = self.receive()
            if answer.get("id") == self.counter:
                if "error" in answer:
                    raise RuntimeError(answer["error"])
                return answer.get("result",{})
            self.events.append(answer)

    def evaluate(self, expression, context=None):
        args={"expression":expression,"awaitPromise":True,"returnByValue":True}
        if context is not None:
            args["contextId"]=context
        out=self.call("Runtime.evaluate",args)
        if "exceptionDetails" in out:
            raise RuntimeError(out["exceptionDetails"])
        return out.get("result",{}).get("value")

profile=ROOT/'.browser-cdp'
profile.mkdir(exist_ok=True)
port_file=profile/'DevToolsActivePort'
if port_file.exists():
    port_file.unlink()
process=subprocess.Popen([r"C:\Program Files\Google\Chrome\Application\chrome.exe", "--headless=new", "--disable-gpu", "--no-first-run", "--disable-background-networking", "--disable-site-isolation-trials", "--disable-features=IsolateOrigins,site-per-process", "--remote-debugging-port=0", f"--user-data-dir={profile}", "about:blank"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, creationflags=subprocess.CREATE_NO_WINDOW)
try:
    for _ in range(100):
        if port_file.exists():
            break
        time.sleep(.05)
    port=port_file.read_text().splitlines()[0]
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list") as response:
        pages=json.load(response)
    browser=CDP(next(p["webSocketDebuggerUrl"] for p in pages if p['type']=='page'))
    browser.call('Runtime.enable')
    browser.call('Page.enable')
    browser.call('Emulation.setDeviceMetricsOverride',{"width":736,"height":1000,"deviceScaleFactor":1,"mobile":False})
    browser.call('Emulation.setEmulatedMedia',{"features":[{"name":"prefers-reduced-motion","value":"reduce"}]})
    browser.call('Page.navigate',{"url":(ROOT/'pocketbot-pushing.preview.html').as_uri()})
    context=None
    for _ in range(100):
        browser.evaluate('1')
        contexts=[e['params']['context'] for e in browser.events if e.get('method')=='Runtime.executionContextCreated']
        for c in reversed(contexts):
            try:
                if browser.evaluate("!!document.getElementById('pp-status')",c['id']):
                    context=c['id'];break
            except RuntimeError:
                pass
        if context:
            break
        time.sleep(.05)
    if context is None:
        raise RuntimeError({'message':'Preview frame was not created','page':browser.evaluate('document.body.innerText.slice(0,400)'),'contexts':contexts,'events':browser.events[-6:]})
    wait="async function wait(fn){for(let i=0;i<400;i++){if(fn())return;await new Promise(r=>setTimeout(r,25));}throw Error('UI timeout: '+document.getElementById('pp-status').textContent)}"
    ready=browser.evaluate("(async()=>{"+wait+";await wait(()=>!document.getElementById('pp-plan').disabled);return {status:document.getElementById('pp-status').textContent,meta:document.getElementById('pp-meta').textContent}})()",context)
    print(json.dumps(ready,ensure_ascii=False))
    screenshot=browser.call('Page.captureScreenshot',{"format":"png","captureBeyondViewport":True})
    (ROOT/'preview.png').write_bytes(base64.b64decode(screenshot['data']))
    tests=(ROOT/'ui-check.js').read_text(encoding='utf-8').replace("parent.postMessage({type:'pocket-ui-test',passed:checks.length,checks},'*');","return {passed:checks.length,checks};").replace("})().catch(error=>parent.postMessage({type:'pocket-ui-test',error:error.stack},'*'));","})()")
    result=browser.evaluate(tests,context)
    (ROOT/'ui-verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False))
    browser.call('Emulation.setDeviceMetricsOverride',{"width":320,"height":1000,"deviceScaleFactor":1,"mobile":False})
    time.sleep(.15)
    narrow=browser.evaluate("({width:innerWidth,scroll:document.documentElement.scrollWidth,status:document.getElementById('pp-status').textContent})",context)
    if narrow['scroll']>narrow['width']:
        raise RuntimeError(f'Narrow overflow: {narrow}')
    (ROOT/'preview-narrow.png').write_bytes(base64.b64decode(browser.call('Page.captureScreenshot',{"format":"png","captureBeyondViewport":True})['data']))
    print(json.dumps({"narrow":narrow},ensure_ascii=False))
    errors=[e['params'] for e in browser.events if e.get('method')=='Runtime.exceptionThrown']
    if errors:
        raise RuntimeError(errors)
finally:
    process.terminate()
    process.wait(timeout=10)
